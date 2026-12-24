"""The recording and keeping of a trajectory, without a robot: a stand-in gives the angles of the arms."""
import json
import math
import random
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

# The card takes a few things from the driver: two helpers of its shared runtime,
# and the name of the lift joint. Neither is on this machine. Stands-in for them,
# with the least they hold, are put in place before the card is imported.
import types
common = types.ModuleType('common')
runtime = types.ModuleType('common.vendor_runtime')


def action_schema(actions, properties):
    props = {'action': {'type': 'string', 'enum': list(actions)}}
    props.update(properties)
    return {'type': 'object', 'properties': props, 'required': ['action'],
            'x-action-params': {name: {'params': params, 'description': description}
                                for name, (params, description) in actions.items()}}


runtime.action_schema = action_schema
runtime.tool = lambda name, kind, description, schema: {'name': name, 'type': kind, 'multiInstance': False,
                                                        'description': description, 'inputSchema': schema}
common.vendor_runtime = runtime
contract = types.ModuleType('joint_contract')
contract.LIFT_MODEL_NAME = 'prismatic_joint'
sys.modules['common'] = common
sys.modules['common.vendor_runtime'] = runtime
sys.modules['joint_contract'] = contract

import teach
from teach import (MAX_STEP_DEG, Recorder, TeachCard, TeachError, TrajectoryStore, angles_between,
                     skill, step_towards, turned_fully)


class FakeRobot:
    """Gives the angles of the arms, changing them by a set amount on every reading."""

    def __init__(self, step_deg=1.0, arms=('left',), unreadable=False):
        self.step_deg = step_deg
        self.arms = arms
        self.unreadable = unreadable
        self.readings = 0
        self.lock = threading.Lock()

    def arm_angles(self, arms):
        with self.lock:
            self.readings += 1
            if self.unreadable:
                raise TeachError('joint_angles_unavailable')
            # Every arm starts hanging, and every joint turns a little at each reading.
            return {arm: [-75.6 + self.step_deg * self.readings] * 7 for arm in arms}


class StoreTests(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.TemporaryDirectory()
        self.addCleanup(self.root.cleanup)
        self.store = TrajectoryStore(self.root.name)

    def record(self, name='pick', arms=('left',)):
        return {'name': name, 'arms': list(arms), 'state': 'recorded', 'end_reason': 'stopped_by_user',
                'recorded_at': '2026-12-24T15:00:00+0800', 'duration_s': 1.0, 'point_count': 3,
                'points': [{arm: [0.0] * 7} for arm in arms] * 3, 'times_ms': [0, 50, 100]}

    def test_a_trajectory_is_kept_under_its_name_and_read_back_whole(self):
        self.store.save(self.record())
        self.assertTrue(self.store.exists('pick'))
        self.assertEqual(self.record(), self.store.load('pick'))

    def test_a_name_may_hold_letters_digits_dashes_and_underscores_only(self):
        for good in ('a', 'Pick-1', 'box_to_shelf', 'x' * 40):
            self.assertEqual(good, self.store.check_name(good))
        for bad in ('', ' pick', 'pick box', '../pick', 'pick/box', 'pick.json', 'x' * 41, None, 7, '纸箱'):
            with self.subTest(name=bad):
                self.assertRaises(TeachError, self.store.check_name, bad)

    def test_a_name_already_taken_is_not_taken_again(self):
        self.store.save(self.record())
        self.assertRaises(TeachError, self.store.check_new, 'pick')

    def test_a_trajectory_that_is_not_there_is_said_so(self):
        self.assertRaises(TeachError, self.store.load, 'nope')
        self.assertRaises(TeachError, self.store.delete, 'nope')

    def test_listed_newest_first_and_without_the_points(self):
        older = {**self.record('old'), 'recorded_at': '2026-12-24T10:00:00+0800'}
        newer = {**self.record('new', ('left', 'right')), 'recorded_at': '2026-12-24T16:00:00+0800'}
        self.store.save(older)
        self.store.save(newer)
        listed = self.store.list()
        self.assertEqual(['new', 'old'], [item['name'] for item in listed])
        self.assertNotIn('points', listed[0])
        self.assertEqual(['left', 'right'], listed[0]['arms'])

    def test_a_file_that_is_not_a_trajectory_is_left_out_of_the_list(self):
        self.store.save(self.record())
        broken = Path(self.root.name) / 'broken'
        broken.mkdir()
        (broken / 'trajectory.json').write_text('{not json', encoding='utf-8')
        self.assertEqual(['pick'], [item['name'] for item in self.store.list()])

    def test_deleted_means_gone(self):
        self.store.save(self.record())
        self.store.delete('pick')
        self.assertFalse(self.store.exists('pick'))
        self.assertFalse(self.store.folder('pick').exists())


class RecorderTests(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.TemporaryDirectory()
        self.addCleanup(self.root.cleanup)
        self.store = TrajectoryStore(self.root.name)

    def test_the_first_point_is_where_the_arms_were_when_recording_began(self):
        robot = FakeRobot()
        recorder = Recorder(self.store, 'pick', ('left',), robot)
        recorder.start()
        time.sleep(0.2)
        record = recorder.stop()
        self.assertEqual('recorded', record['state'])
        self.assertEqual('stopped_by_user', record['end_reason'])
        kept = self.store.load('pick')
        self.assertGreaterEqual(len(kept['points']), 3)
        self.assertEqual(0, kept['times_ms'][0])
        self.assertEqual(record['point_count'], len(kept['points']))
        self.assertLessEqual(kept['times_ms'][-1], 400)

    def test_points_come_every_fifty_milliseconds(self):
        robot = FakeRobot()
        recorder = Recorder(self.store, 'pick', ('left',), robot)
        recorder.start()
        time.sleep(0.6)
        recorder.stop()
        times = self.store.load('pick')['times_ms']
        gaps = [b - a for a, b in zip(times, times[1:])]
        self.assertGreaterEqual(len(times), 8)
        self.assertTrue(all(35 <= gap <= 75 for gap in gaps), gaps)

    def test_both_arms_are_written_down_when_asked_for(self):
        robot = FakeRobot(arms=('left', 'right'))
        recorder = Recorder(self.store, 'both', ('left', 'right'), robot)
        recorder.start()
        time.sleep(0.1)
        recorder.stop()
        kept = self.store.load('both')
        self.assertEqual(['left', 'right'], kept['arms'])
        self.assertEqual({'left', 'right'}, set(kept['points'][0]))

    def test_a_recording_ends_by_itself_at_its_length_limit(self):
        robot = FakeRobot()
        recorder = Recorder(self.store, 'long', ('left',), robot, max_recording_s=0.3)
        recorder.start()
        self.assertTrue(recorder.ended.wait(5))
        record = self.store.load('long')
        self.assertEqual(('recorded', 'length_limit'), (record['state'], record['end_reason']))
        self.assertLessEqual(record['duration_s'], 0.35 + 0.05)

    def test_when_the_angles_can_no_longer_be_read_the_recording_is_kept_as_incomplete(self):
        robot = FakeRobot()
        recorder = Recorder(self.store, 'gap', ('left',), robot)
        recorder.start()
        time.sleep(0.1)
        robot.unreadable = True
        self.assertTrue(recorder.ended.wait(5))
        record = self.store.load('gap')
        self.assertEqual('incomplete', record['state'])
        self.assertTrue(record['end_reason'].startswith('joint_angles_unavailable'), record['end_reason'])
        self.assertGreaterEqual(record['point_count'], 2)

    def test_the_end_of_a_recording_is_told_once_to_whoever_waits_for_it(self):
        told = []
        robot = FakeRobot()
        recorder = Recorder(self.store, 'pick', ('left',), robot, on_ended=told.append)
        recorder.start()
        recorder.stop()
        self.assertEqual(1, len(told))
        self.assertEqual('pick', told[0]['name'])

    def test_stopping_twice_is_harmless_and_keeps_the_first_reason(self):
        robot = FakeRobot()
        recorder = Recorder(self.store, 'pick', ('left',), robot)
        recorder.start()
        first = recorder.stop('stopped_by_user')
        again = recorder.stop('cancelled')
        self.assertEqual('stopped_by_user', first['end_reason'])
        self.assertEqual('stopped_by_user', again['end_reason'])
        self.assertEqual('stopped_by_user', self.store.load('pick')['end_reason'])


class HelperTests(unittest.TestCase):
    def test_a_task_is_sent_by_its_name_with_a_time_limit(self):
        self.assertEqual({'actionId': 'lead_through_start_left_arm', 'args': {}, 'completionTimeoutMs': 30000},
                         skill('lead_through_start_left_arm'))

    def test_how_far_each_joint_turned(self):
        moved = angles_between({'left': [0.0, 10.0]}, {'left': [-5.0, 13.5]})
        self.assertEqual({'left': [-5.0, 3.5]}, moved)

    def test_whether_every_joint_turned_at_least_so_far(self):
        self.assertTrue(turned_fully({'left': [-3.0, 4.0]}, 3.0))
        self.assertFalse(turned_fully({'left': [-2.9, 4.0]}, 3.0))
        self.assertFalse(turned_fully({'left': [-3.0, 4.0], 'right': [0.0]}, 3.0))

    def test_a_step_goes_towards_the_target_but_no_further_than_the_limit(self):
        current = {'left': [0.0, 70.0, 10.0]}
        target = {'left': [10.0, 20.0, -40.0]}
        self.assertEqual({'left': [10.0, 40.0, -20.0]}, step_towards(current, target))
        self.assertEqual(target, step_towards(target, target))


if __name__ == '__main__':
    unittest.main()


class FakeWorker:
    """Stands in for the driver's worker: joint angles, and tasks that end as told."""

    def __init__(self, angles=None, fail_tasks=(), slow_tasks=()):
        self.angles = angles or {}
        self.calls = []
        self.fail_tasks = set(fail_tasks)
        self.slow_tasks = set(slow_tasks)
        self.running = {}
        self.lock = threading.Lock()

    def call(self, method, **params):
        with self.lock:
            self.calls.append((method, dict(params)))
        if method == 'joints.start':
            return {'ok': True}
        if method == 'joints.stop':
            return {'ok': True}
        if method == 'lift.status':
            # Where the torso is when the robot is switched on.
            return {'position': 0.38}
        if method == 'joints.latest':
            return {'states': [{'joint_id': joint, 'position': math.radians(value)} for joint, value in self.angles.items()]}
        if method == 'skills.start':
            name = params['instruction']['actionId']
            self.running[params['action_id']] = name
            if name == 'move_components_json' and not getattr(self, 'still', False):
                # The arms do as asked: each named arm takes the goals it was given, in radians.
                args = params['instruction']['args']
                goals = iter(args['goals'][0])
                for component in args['component_names']:
                    for joint in teach.ARM_JOINTS[component[:-4]]:
                        self.angles[joint] = math.degrees(next(goals))
            return {'ok': True}
        if method == 'skills.status':
            name = self.running.get(params['action_id'])
            if name in self.fail_tasks:
                return {'state': 'failed', 'error': 'refused by the motion system'}
            if name in self.slow_tasks and random.random() < 0.7:
                return {'state': 'running'}
            return {'state': 'succeeded'}
        if method == 'skills.stop':
            self.running.pop(params['action_id'], None)
            return {'state': 'stopped'}
        raise RuntimeError('the worker has no call named ' + method)

    def tasks_asked_for(self):
        with self.lock:
            return [params['instruction']['actionId'] for method, params in self.calls if method == 'skills.start']

    def moves_asked_for(self):
        with self.lock:
            return [params['instruction']['args']['goals'][0] for method, params in self.calls
                    if method == 'skills.start' and params['instruction']['actionId'] == 'move_components_json']


# The robot's own model, as the driver ships it.
URDF = (Path(__file__).resolve().parent / 'cruzr_y1.urdf').read_text(encoding='utf-8')


def hanging(side):
    """The angles of an arm hanging at the robot's side when it is switched on, in degrees.

    As the robot reported them on 2026-12-24: the shoulder pitch at -75.6, the
    shoulder roll at -7.5, and every other joint at 0.
    """
    by_name = dict(zip(teach.ARM_JOINTS[side], HANGING))
    return {joint: by_name[joint] for joint in teach.ARM_JOINTS[side]}


HANGING = (-75.6, -7.5, 0.0, 0.0, 0.0, 0.0, 0.0)


class TeachCardTests(unittest.TestCase):
    def setUp(self):
        import random
        self.root = tempfile.TemporaryDirectory()
        self.addCleanup(self.root.cleanup)
        self.store = TrajectoryStore(self.root.name)
        self.worker = FakeWorker({**hanging('left'), **hanging('right')})
        self.card = TeachCard({'urdf': URDF}, self.worker, store=self.store)
        self.card.dispatch('start', {})

    def wait_for(self, ident, timeout=5):
        deadline = time.time() + timeout
        while time.time() < deadline:
            info = self.card.dispatch('info', {})
            if not info.get('recording') and info['latest'].get('status') is not None or info['latest']:
                if self.card.active is None:
                    return info['latest']
            time.sleep(0.02)
        self.fail('the action did not end')

    def start_recording(self, name='pick', side='left'):
        reply = self.card.dispatch('start_trajectory', {'name': name, 'side': side, 'confirm_motion': True})
        self.assertEqual('running', reply['state'], reply)
        deadline = time.time() + 5
        while self.card.active is not None and time.time() < deadline:
            time.sleep(0.02)
        return self.card.latest

    def test_the_card_offers_its_actions_and_takes_a_confirmation_for_those_that_change_the_arms(self):
        definition = self.card.definition()
        schema = definition['inputSchema']
        actions = schema['x-action-params']
        for name in ('start_trajectory', 'stop_trajectory', 'play', 'stop_motion', 'delete_trajectory', 'list_trajectories', 'info'):
            self.assertIn(name, actions)
        self.assertEqual('error', self.card.dispatch('start_trajectory', {'name': 'pick'})['state'])
        self.assertEqual('error', self.card.dispatch('play', {'name': 'pick'})['state'])
        self.assertEqual('confirm_motion=true is required for an action that changes the arms',
                         self.card.dispatch('start_trajectory', {'name': 'pick'})['error'])
        self.assertEqual([], self.worker.tasks_asked_for())

    def test_recording_begins_with_lead_through_and_the_arm_is_kept_until_it_is_asked_to_end(self):
        ended = self.start_recording('pick')
        self.assertEqual('completed', ended['status'], ended)
        self.assertEqual(['lead_through_start_left_arm'], self.worker.tasks_asked_for())
        self.assertEqual({'left': 'lead_through'}, self.card.dispatch('info', {})['held'])
        # While the arm is led, nothing else may begin.
        busy = self.card.dispatch('start_trajectory', {'name': 'again', 'confirm_motion': True})
        self.assertEqual(('error', 'arms_are_in_use:left'), (busy['state'], busy['error']))
        self.assertEqual('error', self.card.dispatch('play', {'name': 'pick', 'confirm_motion': True})['state'])
        # The right arm was not asked for and is not kept.
        self.assertNotIn('lead_through_start_right_arm', self.worker.tasks_asked_for())
        stopped = self.card.dispatch('stop_trajectory', {'confirm_motion': True})
        self.assertEqual('idle', stopped['state'], stopped)
        self.assertEqual('stopped_by_user', stopped['result']['recording']['end_reason'])
        self.assertEqual({}, self.card.dispatch('info', {})['held'])
        self.assertEqual(['lead_through_start_left_arm', 'lead_through_stop_left_arm'], self.worker.tasks_asked_for())

    def test_both_arms_when_asked_for(self):
        self.start_recording('both', side='both')
        self.assertEqual({'left': 'lead_through', 'right': 'lead_through'}, self.card.dispatch('info', {})['held'])
        self.assertEqual(['lead_through_start_left_arm', 'lead_through_start_right_arm'], self.worker.tasks_asked_for())

    def test_if_lead_through_cannot_begin_nothing_is_kept_and_nothing_is_recorded(self):
        self.worker.fail_tasks = {'lead_through_start_left_arm'}
        ended = self.start_recording()
        self.assertEqual('error', ended['status'])
        self.assertTrue(ended['result']['error'].startswith('task_failed:lead_through_start_left_arm'), ended)
        self.assertEqual({}, self.card.dispatch('info', {})['held'])
        self.assertFalse(self.store.exists('pick'))

    def test_if_lead_through_cannot_end_the_arm_stays_kept_and_it_is_said(self):
        self.start_recording()
        self.worker.fail_tasks = {'lead_through_stop_left_arm'}
        stopped = self.card.dispatch('stop_trajectory', {'confirm_motion': True})
        self.assertEqual('error', stopped['state'])
        self.assertTrue(stopped['error'].startswith('lead_through_may_not_have_ended'), stopped)
        self.assertEqual({'left': 'lead_through'}, self.card.dispatch('info', {})['held'])
        # Once it can be ended, stopping again lets the arm go.
        self.worker.fail_tasks = set()
        stopped = self.card.dispatch('stop_motion', {'confirm_motion': True})
        self.assertEqual('idle', stopped['state'], stopped)
        self.assertEqual({}, self.card.dispatch('info', {})['held'])

    def test_closing_the_card_ends_lead_through_and_lets_go_of_the_arms(self):
        self.start_recording()
        reply = self.card.dispatch('stop', {})
        self.assertEqual('idle', reply['state'], reply)
        self.assertEqual({}, self.card.dispatch('info', {})['held'])
        self.assertIn('lead_through_stop_left_arm', self.worker.tasks_asked_for())

    def test_a_trajectory_is_played_back_through_its_points_and_the_arms_are_let_go_afterwards(self):
        # A natural take: the arm hangs as the robot is switched on, and is led
        # so that the shoulder turns outwards, the other joints staying put.
        # Its way is clear, as the collision model itself says.
        start = list(HANGING)
        middle = [-75.6, -7.5, 45.0, 0.0, 0.0, 0.0, 0.0]
        end = [-75.6, -7.5, 90.0, 0.0, 0.0, 0.0, 0.0]
        self.store.save({'name': 'pick', 'arms': ['left'], 'state': 'recorded', 'end_reason': 'stopped_by_user',
                         'recorded_at': '2026-12-24T15:00:00+0800', 'duration_s': 0.1, 'point_count': 3,
                         'points': [{'left': start}, {'left': middle}, {'left': end}], 'times_ms': [0, 50, 100]})
        self.worker.calls.clear()
        reply = self.card.dispatch('play', {'name': 'pick', 'speed': '1x', 'confirm_motion': True})
        self.assertEqual('running', reply['state'], reply)
        deadline = time.time() + 10
        while self.card.active is not None and time.time() < deadline:
            time.sleep(0.02)
        result = self.card.latest
        self.assertEqual('completed', result['status'], result)
        self.assertEqual('played', result['result']['result'])
        self.assertEqual(3, result['result']['point_count'])
        self.assertEqual({}, self.card.dispatch('info', {})['held'])
        goals = self.worker.moves_asked_for()
        # The arm began where the recording began, so it was not moved to get there.
        # Then it went to the middle point, 45 degrees of shoulder yaw, and to the
        # end, 90 degrees, in steps of at most 30 degrees each.
        yaw = [math.degrees(goal[2]) for goal in goals]
        self.assertEqual([30.0, 45.0, 75.0, 90.0], [round(value, 6) for value in yaw], yaw)
        for goal in goals:
            self.assertAlmostEqual(math.radians(HANGING[0]), goal[0])
            self.assertAlmostEqual(math.radians(HANGING[1]), goal[1])
        previous = [math.radians(v) for v in HANGING]
        for goal in goals:
            for before, after in zip(previous, goal):
                self.assertLessEqual(abs(math.degrees(after - before)), teach.MAX_STEP_DEG + 1e-6)
            previous = goal

    def play_to(self, left_goal, name='try'):
        """Play a one-point trajectory that takes the left arm from hanging to these angles."""
        self.store.save({'name': name, 'arms': ['left'], 'state': 'recorded', 'end_reason': 'stopped_by_user',
                         'recorded_at': '2026-12-24T15:00:00+0800', 'duration_s': 0.05, 'point_count': 2,
                         'points': [{'left': [-75.6, -7.5, 0.0, 0.0, 0.0, 0.0, 0.0]}, {'left': list(left_goal)}],
                         'times_ms': [0, 50]})
        self.worker.moves_asked_for() and self.worker.calls.clear()
        self.card.dispatch('play', {'name': name, 'confirm_motion': True})
        deadline = time.time() + 10
        while self.card.active is not None and time.time() < deadline:
            time.sleep(0.02)
        return self.card.latest

    def test_a_move_that_would_bring_an_arm_against_the_body_is_not_made(self):
        # Found with the collision model itself: from hanging, turning the
        # shoulder roll to 40 degrees folds the arm towards the torso, and
        # with the shoulder yaw at 90 and the elbow at -80 towards the column.
        for roll, yaw, elbow, part in ((40.0, 0.0, 0.0, 'torso'), (-7.5, 90.0, -80.0, 'column')):
            with self.subTest(roll=roll, yaw=yaw, elbow=elbow):
                latest = self.play_to([-75.6, roll, yaw, elbow, 0.0, 0.0, 0.0])
                self.assertEqual('error', latest['status'], latest)
                error = latest['result']['error']
                self.assertTrue(error.startswith('move_not_made:self_collision:'), error)
                self.assertIn(part, error)
                # The arm began hanging, where the recording began, so nothing was
                # asked of the motion system at all: not a step was made towards
                # the place that is not clear.
                self.assertEqual([], self.worker.moves_asked_for(), latest)
                self.assertEqual({}, self.card.dispatch('info', {})['held'])

    def test_a_way_that_is_clear_is_made(self):
        latest = self.play_to([-75.6, -7.5, 90.0, 0.0, 0.0, 0.0, 0.0], name='clear')
        self.assertEqual('completed', latest['status'], latest)
        self.assertTrue(self.worker.moves_asked_for())

    def test_without_the_robot_model_no_arm_is_moved(self):
        card = TeachCard({}, self.worker, store=self.store)
        self.assertEqual('arm_urdf_unavailable', card.arm_model_error)
        self.store.save({'name': 'pick', 'arms': ['left'], 'state': 'recorded', 'end_reason': 'stopped_by_user',
                         'recorded_at': '2026-12-24T15:00:00+0800', 'duration_s': 0.05, 'point_count': 2,
                         'points': [{'left': [-75.6, -7.5, 0.0, 0.0, 0.0, 0.0, 0.0]}, {'left': [-75.6, -7.5, 90.0, 0.0, 0.0, 0.0, 0.0]}],
                         'times_ms': [0, 50]})
        card.dispatch('start', {})
        card.dispatch('play', {'name': 'pick', 'confirm_motion': True})
        deadline = time.time() + 10
        while card.active is not None and time.time() < deadline:
            time.sleep(0.02)
        self.assertEqual('error', card.latest['status'])
        self.assertTrue(card.latest['result']['error'].startswith('arm_model_unavailable:'), card.latest)
        self.assertEqual([], self.worker.moves_asked_for())

    def test_without_the_position_of_the_torso_no_arm_is_moved(self):
        self.worker.calls.clear()
        real_call = self.worker.call

        def call(method, **params):
            if method == 'lift.status':
                return {'position': None}
            return real_call(method, **params)
        self.worker.call = call
        latest = self.play_to([-75.6, -7.5, 90.0, 0.0, 0.0, 0.0, 0.0], name='no_torso')
        self.assertEqual('error', latest['status'], latest)
        self.assertEqual('torso_position_unavailable', latest['result']['error'])
        self.assertEqual([], self.worker.moves_asked_for())
        self.assertEqual({}, self.card.dispatch('info', {})['held'])

    def test_a_trajectory_being_recorded_or_played_is_not_deleted(self):
        self.start_recording('pick')
        reply = self.card.dispatch('delete_trajectory', {'name': 'pick', 'confirm_motion': True})
        self.assertEqual('error', reply['state'])
        self.assertTrue(reply['error'].startswith('stop the recording'))

    def test_an_arm_that_does_not_come_to_the_recorded_angles_stops_the_playback(self):
        self.store.save({'name': 'far', 'arms': ['left'], 'state': 'recorded', 'end_reason': 'stopped_by_user',
                         'recorded_at': '2026-12-24T15:00:00+0800', 'duration_s': 0.1, 'point_count': 2,
                         'points': [{'left': [-75.6] * 7}, {'left': [40.0] * 7}], 'times_ms': [0, 50]})
        # The motion system answers that every move succeeded, yet the arms do not move:
        # the worker is told not to carry a move through. The card reads the angles
        # back and is not to be fobbed off with the answer alone.
        self.worker.still = True
        reply = self.card.dispatch('play', {'name': 'far', 'confirm_motion': True})
        self.assertEqual('running', reply['state'], reply)
        deadline = time.time() + 20
        while self.card.active is not None and time.time() < deadline:
            time.sleep(0.02)
        self.assertEqual('error', self.card.latest['status'])
        self.assertEqual('arms_did_not_reach_the_recorded_angles', self.card.latest['result']['error'])
        self.assertEqual({}, self.card.dispatch('info', {})['held'])

"""The recording and keeping of a trajectory, without a robot: a stand-in gives the angles of the arms."""
import json
import math
import random
import queue
import tempfile
import threading
import time
import unittest
from pathlib import Path

from unittest.mock import Mock, patch
from cards import MotionGate
from canvas_lifecycle import CanvasCard
from arm_collision import MARGIN_M
import board_follow
import board_play
from factory_ros import ARM_STATE_TOPIC, FactorySensors, arm_motor_sample
from native_backend import NativeBackend
import teach
from teach import Recorder, TeachCard, TeachError, TrajectoryStore, skill, step_towards


class MotorTests(unittest.TestCase):
    def frame(self, nano=0):
        names = [joint.replace('_joint','_motor') for side in ('left','right') for joint in teach.ARM_JOINTS[side]]
        items = [dict(name=n, id=i, control_mode=2, status=0, error_code=0)
                 for i,n in enumerate(names+['prismatic_motor'],1)]
        return {'header':{'stamp':{'sec':1777325905,'nanosec':nano}},'act_item':items[::-1]}

    def test_bad_motor_id_mapping_and_missing_feedback_rejected(self):
        for change in ({'id':2}, {'name':'L_wrist_pitch_motor'}, {'error_code':False}, {'control_mode':128}):
            msg = self.frame()
            msg['act_item'][-1].update(change)
            with self.assertRaises(ValueError):
                arm_motor_sample(msg)
        msg = self.frame()
        msg['act_item'].pop()
        with self.assertRaises(ValueError):
            arm_motor_sample(msg)

    def test_diagnostic_preserves_transient_error_and_never_confirms_safety(self):
        sensors = FactorySensors()
        shared = sensors.readers[('joints','')] = Mock()
        for gap in [0,200_000_000,50_000_000]:
            ws = Mock()
            first = self.frame()
            first['act_item'][-1]['error_code'] = 7
            ws.recv.side_effect = [json.dumps({'op':'publish','topic':ARM_STATE_TOPIC,'msg':m})
                                   for m in (first,self.frame(gap))]
            if gap == 50_000_000:
                out = sensors.arm_diagnostics(Mock(return_value=ws))
                self.assertEqual([1],out['previous_nonzero_error_ids'])
                self.assertEqual([],out['nonzero_error_ids'])
                self.assertEqual('R_wrist_pitch_motor',out['motors'][-1]['name'])
                self.assertIsNone(out['estop'])
                self.assertIsNone(out['fault'])
                self.assertIsNone(out['lead_through'])
            else:
                with self.assertRaisesRegex(RuntimeError,'gap_or_duplicate'):
                    sensors.arm_diagnostics(Mock(return_value=ws))
            ws.close.assert_called_once()
            self.assertEqual('subscribe',json.loads(ws.send.call_args.args[0])['op'])
        shared.close.assert_not_called()

    def test_arm_safety_splits_the_feedback_and_keeps_emergency_and_faults(self):
        sensors = FactorySensors()
        sample = arm_motor_sample(self.frame())
        sample['previous_nonzero_error_ids'] = []
        sensors.arm_diagnostics = Mock(return_value=sample)
        clean = sensors.arm_safety()
        self.assertEqual({'left_arm': {'available': True, 'estop': False, 'fault': False},
                          'right_arm': {'available': True, 'estop': False, 'fault': False}}, clean)

        def changed(name, **fields):
            value = arm_motor_sample(self.frame())
            value['previous_nonzero_error_ids'] = []
            next(m for m in value['motors'] if m['name'] == name).update(fields)
            sensors.arm_diagnostics.return_value = value
            return sensors.arm_safety()

        stopped = changed('L_shoulder_pitch_motor', control_mode=4)
        self.assertTrue(stopped['left_arm']['estop'])
        self.assertFalse(stopped['right_arm']['estop'])
        faulted = changed('R_wrist_pitch_motor', error_code=7)
        self.assertTrue(faulted['right_arm']['fault'])
        warned = changed('L_elbow_roll_motor', status=1)
        self.assertTrue(warned['left_arm']['fault'])
        errored = changed('R_elbow_yaw_motor', control_mode=6)
        self.assertTrue(errored['right_arm']['fault'])
        value = arm_motor_sample(self.frame())
        value['previous_nonzero_error_ids'] = [1]
        sensors.arm_diagnostics.return_value = value
        self.assertTrue(sensors.arm_safety()['left_arm']['fault'])


class JointOwnerTests(unittest.TestCase):
    def test_the_shared_stream_closes_only_after_its_last_owner_leaves(self):
        for first, last in (('teach', 'default'), ('default', 'teach')):
            with self.subTest(first=first), patch('factory_ros.Subscription') as subscription:
                reader = subscription.return_value.start.return_value
                backend = NativeBackend(Mock(), Mock(), FactorySensors())
                for owner in ('default', 'teach', 'teach'):
                    # The joints card names no owner.
                    backend.call('joints.start', {} if owner == 'default' else {'owner': owner})
                subscription.assert_called_once()
                self.assertTrue(backend.call('joints.stop', {'owner': first})['deferred'])
                reader.close.assert_not_called()
                self.assertEqual('idle', backend.call('joints.stop', {'owner': last})['state'])
                reader.close.assert_called_once()


class FakeRobot:
    """Gives the angles of the arms, changing them by a set amount on every reading."""

    def __init__(self, step_deg=1.0, arms=('left',), unreadable=False):
        self.step_deg = step_deg
        self.arms = arms
        self.unreadable = unreadable
        self.readings = 0
        self.lock = threading.Lock()

    def sample(self, arms):
        return self.arm_angles(arms), None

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
        self.assertRaises(TeachError, self.store.save, self.record(arms=('right',)))
        self.assertEqual(self.record(), TrajectoryStore(self.root.name).load('pick'))

    def test_failed_flush_does_not_publish_partial_data(self):
        with patch('teach.os.fsync', side_effect=OSError('disk full')):
            self.assertRaises(OSError, self.store.save, self.record())
        self.assertFalse(self.store.exists('pick'))
        self.assertEqual([], list(self.store.folder('pick').iterdir()))
        self.store.save(self.record())
        self.assertEqual(self.record(), self.store.load('pick'))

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

    def test_a_step_goes_towards_the_target_but_no_further_than_the_limit(self):
        current = {'left': [0.0, 70.0, 10.0]}
        target = {'left': [10.0, 20.0, -40.0]}
        self.assertEqual({'left': [10.0, 40.0, -20.0]}, step_towards(current, target))
        self.assertEqual(target, step_towards(target, target))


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
            return {'timing': {'source_stamp_ns': time.monotonic_ns()}, 'transport': {'receive_age_s': 0},
                    'states': [{'joint_id': joint, 'position': math.radians(value)} for joint, value in self.angles.items()]}
        if method == 'battery.latest':
            return {'available': True, 'soc_percent': 80, 'charging': False}
        if method == 'estop.latest':
            return {'estop': False, 'fault': False, 'coverage_complete': True}
        if method == 'chassis.status':
            return {'moving': False, 'mode': 'CHASSIS_MODE_AUTONOMOUS', 'fault':False, 'estop':False}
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
URDF = (Path(__file__).resolve().parents[1] / 'resource' / 'cruzr_y1.urdf').read_text(encoding='utf-8')


def hanging(side):
    """Rounded /mc/joint_states snapshot; only shoulder pitch changes sign."""
    values = HANGING if side == 'left' else (-HANGING[0], *HANGING[1:])
    return dict(zip(teach.ARM_JOINTS[side], values))


HANGING = (-75.6, -7.5, 0.0, 0.0, 0.0, 0.0, 0.0)


class TeachCardTests(unittest.TestCase):
    def setUp(self):
        import random
        self.root = tempfile.TemporaryDirectory()
        self.addCleanup(self.root.cleanup)
        self.store = TrajectoryStore(self.root.name)
        self.worker = FakeWorker({**hanging('left'), **hanging('right')})
        self.notify = Mock()
        self.gate = MotionGate()
        self.card = TeachCard({'urdf': URDF, 'playback_backend': 'factory'}, self.worker, self.gate,
                              store=self.store, notify=self.notify)
        self.card.dispatch('start', {})
        self.addCleanup(self.card.dispatch, 'stop', {})

    def fake_playback(self):
        def move(step, cancel):
            self.assertFalse(cancel.is_set())
            self.worker.call('skills.start', action_id='mock', instruction={'actionId':'move_components_json',
                'args':{'component_names':[a+'_arm' for a in step],
                        'goals':[[math.radians(v) for a in step for v in step[a]]]}})
        self.card.robot.require_protected_playback = Mock()
        self.card.robot.run_move = move

    def fake_board_play(self, auto_end='done', start_error=None):
        holder = {}

        def make(urdf):
            holder['play'] = FakeBoardPlay(urdf, auto_end=auto_end, start_error=start_error)
            return holder['play']

        self.card.playback_backend = 'board'
        self.card.play_factory = make
        return holder

    def wait_for(self, ident, timeout=5):
        deadline = time.time() + timeout
        while time.time() < deadline:
            info = self.card.dispatch('info', {})
            if info['latest'].get('action_id') == ident:
                return info['latest']
            time.sleep(0.02)
        self.fail('the action did not end')

    def start_recording(self, name='pick', side='left'):
        reply = self.card.dispatch('start_trajectory', {'name': name, 'side': side, 'mode': 'lead_through',
                                                        'confirm_motion': True})
        self.assertEqual('running', reply['state'], reply)
        deadline = time.time() + 5
        while self.card.active is not None and time.time() < deadline:
            time.sleep(0.02)
        return self.card.latest

    def test_the_card_offers_its_actions_and_takes_a_confirmation_for_those_that_change_the_arms(self):
        definition = CanvasCard(self.card).get_tool()
        schema = definition['inputSchema']
        actions = schema['x-action-params']
        for name in ('start_trajectory', 'stop_trajectory', 'play', 'home', 'stop_motion', 'delete_trajectory',
                     'list_trajectories', 'info'):
            self.assertIn(name, actions)
        self.assertEqual('error', self.card.dispatch('start_trajectory', {'name': 'pick'})['state'])
        self.assertEqual('error', self.card.dispatch('play', {'name': 'pick'})['state'])
        self.assertEqual('confirm_motion=true is required for physical motion',
                         self.card.dispatch('start_trajectory', {'name': 'pick'})['error'])
        self.assertEqual([], self.worker.tasks_asked_for())

    def home(self, **args):
        home = FakeHome(URDF, **args)
        self.card.home_factory = lambda urdf: home
        self.assertEqual('error', self.card.dispatch('home', {})['state'])
        self.assertFalse(home.started)
        reply = self.card.dispatch('home', {'confirm_motion': True})
        self.assertEqual('running', reply['state'], reply)
        latest = self.wait_for(reply['action_id'])
        self.assertIsNone(self.gate.owner)
        return home, latest

    def test_home_homes_the_arms_through_the_board(self):
        home, latest = self.home(arms=['left'], skipped={'right': 'already_home'})
        self.assertEqual('completed', latest['status'], latest)
        self.assertEqual('home', latest['result']['result'])
        self.assertEqual('board', latest['result']['backend'])
        self.assertEqual(['left'], latest['result']['arms'])
        self.assertEqual({'right': 'already_home'}, latest['result']['skipped'])
        self.assertTrue(home.started)
        self.assertEqual([], self.worker.tasks_asked_for())

    def test_home_fails_when_the_board_cannot_reach_the_pose(self):
        home, latest = self.home(ended='arm_did_not_reach_home')
        self.assertEqual('error', latest['status'], latest)
        self.assertIn('home_failed:arm_did_not_reach_home', latest['result']['error'])
        self.assertTrue(home.stopped)
        self.assertEqual([], self.worker.tasks_asked_for())

    def test_board_playback_runs_and_lets_go_afterwards(self):
        holder = self.fake_board_play()
        latest = self.play_to(list(HANGING), name='board')
        self.assertEqual('completed', latest['status'], latest)
        self.assertEqual('board', latest['result']['backend'])
        player = holder['play']
        self.assertIsNotNone(player.started)
        self.assertTrue(player.stopped)
        self.assertEqual([], self.worker.moves_asked_for())
        self.assertIsNone(self.gate.owner)

    def test_board_playback_reports_a_board_failure(self):
        self.fake_board_play(auto_end='arm_does_not_follow')
        latest = self.play_to(list(HANGING), name='board')
        self.assertEqual('error', latest['status'], latest)
        self.assertIn('playback_failed:arm_does_not_follow', latest['result']['error'])
        self.assertIsNone(self.gate.owner)

    def test_stopping_board_playback_stops_the_session(self):
        holder = self.fake_board_play(auto_end=None)
        self.store.save(self.take('board', [list(HANGING), list(HANGING), list(HANGING)]))
        reply = self.card.dispatch('play', {'name': 'board', 'confirm_motion': True})
        self.assertEqual('running', reply['state'], reply)
        deadline = time.time() + 2
        while 'play' not in holder and time.time() < deadline:
            time.sleep(.02)
        player = holder['play']
        self.assertTrue(player.ready.wait(2))
        self.card.dispatch('stop_motion', {})
        latest = self.wait_for(reply['action_id'])
        self.assertIn('playback_cancelled', latest['result']['error'])
        self.assertTrue(player.stopped)
        self.assertIsNone(self.gate.owner)

    def test_board_playback_start_failure_is_reported(self):
        self.fake_board_play(start_error=board_play.BoardPlayError('no_board'))
        latest = self.play_to(list(HANGING), name='board')
        self.assertEqual('error', latest['status'], latest)
        self.assertIn('playback_start_failed:no_board', latest['result']['error'])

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
        stopped = self.card.dispatch('stop_trajectory', {})
        self.assertEqual('idle', stopped['state'], stopped)
        self.assertEqual('stopped_by_user', stopped['result']['recording']['end_reason'])
        self.assertEqual({}, self.card.dispatch('info', {})['held'])
        self.assertEqual(['lead_through_start_left_arm', 'lead_through_stop_left_arm'], self.worker.tasks_asked_for())

    def test_both_arms_when_asked_for(self):
        self.start_recording('both', side='both')
        self.assertEqual({'left': 'lead_through', 'right': 'lead_through'}, self.card.dispatch('info', {})['held'])
        self.assertEqual(['lead_through_start_left_arm', 'lead_through_start_right_arm'], self.worker.tasks_asked_for())

    def test_partial_start_rolls_back_and_retains_gate_if_cleanup_fails(self):
        self.worker.fail_tasks = {'lead_through_start_right_arm', 'lead_through_stop_left_arm'}
        result = self.start_recording(side='both')
        self.assertIn('cleanup', result['result'])
        self.assertIn('lead_through_stop_left_arm', self.worker.tasks_asked_for())
        self.assertEqual({'left': 'lead_through'}, self.card.held)
        with self.assertRaises(ValueError):
            self.gate.claim('arm_gesture')
        self.worker.fail_tasks.clear()
        self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])
        self.assertIsNone(self.gate.owner)
        self.assertFalse(self.store.exists('pick'))

    def test_auto_end_releases_gate_and_leaves_shared_subscription_alive(self):
        self.card = TeachCard({'data_dir':self.root.name, 'max_recording_s':.1}, self.worker,
                              self.gate, urdf=URDF, notify=self.notify)
        self.addCleanup(self.card.dispatch, 'stop', {})
        started = self.start_recording()
        self.assertEqual(self.gate.owner, started['action_id'])
        self.assertEqual(.1, self.card.max_recording_s)
        deadline = time.monotonic() + 3
        while self.gate.owner and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIsNone(self.gate.owner)
        self.assertEqual('length_limit', self.store.load('pick')['end_reason'])
        saved = self.store.load('pick')
        self.assertEqual(round((saved['point_count']-1)*1000/saved['times_ms'][-1],2), saved['actual_hz'])
        self.assertEqual('lead_through_stop_left_arm', self.worker.tasks_asked_for()[-1])
        self.assertNotIn('joints.stop', [method for method, _ in self.worker.calls])
        self.notify.assert_called_once_with(started['action_id'], 'completed', started['result'], 'teach')

    def test_only_closing_the_card_gives_up_its_own_joint_subscription(self):
        def stops():
            return [params for method, params in self.worker.calls if method == 'joints.stop']
        self.start_recording()
        self.worker.fail_tasks = {'lead_through_stop_left_arm'}
        self.assertEqual('error', self.card.dispatch('stop', {})['state'])
        self.assertEqual([], stops())  # the next try still needs feedback
        self.worker.fail_tasks = set()
        self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])
        self.assertEqual([], stops())
        self.assertEqual('idle', self.card.dispatch('stop', {})['state'])
        self.assertEqual([{'owner': 'teach'}], stops())
        self.assertEqual('idle', self.card.dispatch('stop', {})['state'])
        self.assertEqual(1, len(stops()))

    def test_late_end_of_recording_does_not_repeat_a_failed_stop(self):
        resume, told = threading.Event(), threading.Event()
        self.addCleanup(resume.set)
        real = Recorder.__init__
        def init(recorder, *args, **kw):
            on_ended = kw['on_ended']
            def late(record):
                resume.wait(3)
                on_ended(record)
                told.set()
            real(recorder, *args, **{**kw, 'on_ended': late})
        with patch.object(Recorder, '__init__', init):
            self.start_recording()
        self.worker.fail_tasks = {'lead_through_stop_left_arm'}
        self.assertEqual('error', self.card.dispatch('stop_motion', {})['state'])
        resume.set()
        self.assertTrue(told.wait(3))
        self.assertIsNone(self.card.stopping)
        self.assertEqual(1, self.worker.tasks_asked_for().count('lead_through_stop_left_arm'))
        self.worker.fail_tasks = set()
        self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])
        self.assertIsNone(self.gate.owner)

    def test_stop_renews_a_subscription_lost_with_the_worker(self):
        self.start_recording()
        real = self.worker.call
        state = {'subscribed': False, 'refuse': True}
        def call(method, **kw):
            if method == 'joints.start':
                if state['refuse']:
                    raise RuntimeError('worker_unavailable')
                state['subscribed'] = True
            if method == 'joints.latest' and not state['subscribed']:
                raise RuntimeError('factory_subscription_not_started')
            return real(method, **kw)
        self.worker.call = call
        # Without feedback the arm is still asked to leave lead-through, and stays kept.
        self.assertEqual('error', self.card.dispatch('stop_motion', {})['state'])
        self.assertIn('lead_through_stop_left_arm', self.worker.tasks_asked_for())
        self.assertEqual({'left': 'settling'}, self.card.held)
        self.assertIsNotNone(self.gate.owner)
        state['refuse'] = False
        self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])
        self.assertEqual({}, self.card.held)
        self.assertIsNone(self.gate.owner)

    def test_interrupt_hooks_end_the_action_and_leave_the_card_open(self):
        card = CanvasCard(self.card)
        card.dispatch('start', {})
        hooks = card.get_tool()['inputSchema']['x-hooks']
        self.assertEqual({'on_interrupt_motion', 'on_interrupt_all'}, set(hooks))
        for number, hook in enumerate(hooks.values()):
            self.start_recording('take%d' % number)
            self.assertEqual('idle', card.dispatch(hook['action'], {})['state'])
            self.assertTrue(card.started)
            self.assertTrue(self.card.joints_started)
            self.assertIsNone(self.gate.owner)

    def test_driver_shutdown_waits_for_lead_through_to_end(self):
        card = CanvasCard(self.card)
        card.dispatch('start', {})
        self.start_recording()
        real = self.card.robot.run_task
        def slow(task):
            time.sleep(.3)
            return real(task)
        self.card.robot.run_task = slow
        with patch.object(teach, 'STOP_REPLY_S', .01):
            self.assertEqual('idle', card.stop()['state'])
        self.assertEqual({}, self.card.held)
        self.assertFalse(self.card.joints_started)
        self.assertIsNone(self.gate.owner)

    def test_lost_start_of_one_arm_is_settled_before_the_other_leaves_lead_through(self):
        real = self.worker.call
        def call(method, **kw):
            out = real(method, **kw)
            if method == 'skills.start' and kw['instruction']['actionId'] == 'lead_through_start_right_arm':
                raise RuntimeError('worker_unavailable: TimeoutError')
            return out
        self.worker.call = call
        ended = self.start_recording(side='both')
        self.assertIn('task_start_failed:lead_through_start_right_arm', ended['result']['error'])
        self.assertNotIn('cleanup', ended['result'])
        order = [(m, p.get('instruction', {}).get('actionId')) for m, p in self.worker.calls if m in ('skills.start', 'skills.stop')]
        self.assertEqual([('skills.start', 'lead_through_start_left_arm'), ('skills.start', 'lead_through_start_right_arm'),
                          ('skills.stop', None), ('skills.start', 'lead_through_stop_left_arm'),
                          ('skills.start', 'lead_through_stop_right_arm')], order)
        self.assertEqual({}, self.card.held)
        self.assertIsNone(self.gate.owner)

    def test_lost_answers_do_not_stop_the_exit_from_lead_through(self):
        self.start_recording()
        real = self.worker.call
        lost = {'skills.start', 'skills.status'}
        def call(method, **kw):
            out = real(method, **kw)
            if method in lost:
                lost.discard(method)
                raise RuntimeError('worker_unavailable: TimeoutError')
            return out
        self.worker.call = call
        self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])
        self.assertFalse(lost)
        self.assertNotIn('skills.stop', [method for method, _ in self.worker.calls])
        self.assertEqual(1, self.worker.tasks_asked_for().count('lead_through_stop_left_arm'))
        self.assertIsNone(self.gate.owner)

    def test_interrupted_task_is_not_taken_for_ended(self):
        real = self.worker.call
        def call(method, **kw):
            out = real(method, **kw)
            return {'state': 'interrupted'} if method == 'skills.status' else out
        self.worker.call = call
        with patch.object(teach, 'SETTLE_S', .2):
            ended = self.start_recording()
            self.assertIn('task_interrupted:lead_through_start_left_arm', ended['result']['error'])
            self.assertEqual({'left': 'lead_through'}, self.card.held)
            self.assertIsNotNone(self.gate.owner)
            self.worker.call = real
            self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])

    def test_failed_unsubscribe_is_reported_and_retried_without_holding_the_gate(self):
        real = self.worker.call
        def call(method, **kw):
            if method == 'joints.stop':
                raise RuntimeError('worker_unavailable')
            return real(method, **kw)
        self.worker.call = call
        reply = self.card.dispatch('stop', {})
        self.assertIn('joint_subscription_release_unconfirmed', reply['error'])
        self.assertIsNone(self.gate.owner)
        self.worker.call = real
        self.assertEqual('idle', self.card.dispatch('stop', {})['state'])
        self.assertFalse(self.card.joints_started)

    def test_repeated_small_moves_cannot_creep_past_the_margin(self):
        model = self.card.collision_model
        def arms(elbow):
            left = [math.radians(v) for v in (-60., 0., 0., elbow, 0., 0., 0.)]
            right = [math.radians(v) for v in (60., 0., 0., 0., 0., 0., 0.)]
            return {'left': left, 'right': right}
        def closest(elbow):
            return min(model.clearances(arms(elbow), .38).values())
        elbow = 0.
        while elbow > -110:
            try:
                model.check_path(arms(elbow), arms(elbow - .5), .38)
            except ValueError:
                break
            elbow -= .5
        self.assertGreaterEqual(closest(elbow), MARGIN_M)
        self.assertLess(closest(elbow - .5), MARGIN_M)
        inside = elbow - 1
        with self.assertRaisesRegex(ValueError, 'already within 2 cm of .* and would get closer'):
            model.check_path(arms(inside), arms(inside - .5), .38)
        model.check_path(arms(inside), arms(elbow + 10), .38)  # the way out stays open

    def test_real_backend_without_arm_feedback_refuses_lead_through(self):
        rpc = Mock()
        rpc.call.side_effect = lambda board, service, method, args=None: {
            'GetStatus': {'value': {'is_active': False, 'trigger_sources': []}},
            'ObserveStatus': {'current': {'estop': False, 'fault': False}},
            'GetJointIds': {'ok': {'value': ['joint-torso-lift']}},
            'ObserveStatuses': {'current': {'statuses': [
                {'joint_id': 'joint-torso-lift', 'estop': False, 'fault': False}]}}}[method]
        backend, real = NativeBackend(Mock(), rpc, Mock()), self.worker.call
        self.worker.call = lambda method, **kw: backend.call(method, kw) if method == 'estop.latest' else real(method, **kw)
        self.assertEqual('estop_or_fault_active_or_unknown', self.start_recording()['result']['error'])
        self.assertEqual([], self.worker.tasks_asked_for())

    def test_real_backend_with_arm_feedback_allows_lead_through(self):
        rpc = Mock()
        rpc.call.side_effect = lambda board, service, method, args=None: {
            'GetStatus': {'value': {'is_active': False, 'trigger_sources': []}},
            'ObserveStatus': {'current': {'estop': False, 'fault': False}},
            'GetJointIds': {'ok': {'value': ['joint-torso-lift']}},
            'ObserveStatuses': {'current': {'statuses': [
                {'joint_id': 'joint-torso-lift', 'estop': False, 'fault': False}]}}}[method]
        factory = Mock()
        factory.arm_safety.return_value = {
            'left_arm': {'available': True, 'estop': False, 'fault': False},
            'right_arm': {'available': True, 'estop': False, 'fault': False}}
        backend, real = NativeBackend(Mock(), rpc, factory), self.worker.call
        self.worker.call = lambda method, **kw: backend.call(method, kw) if method == 'estop.latest' else real(method, **kw)
        try:
            ended = self.start_recording('safety')
            self.assertEqual('completed', ended['status'], ended)
            self.assertEqual(['lead_through_start_left_arm'], self.worker.tasks_asked_for())
            self.assertEqual({'left': 'lead_through'}, self.card.dispatch('info', {})['held'])
        finally:
            self.worker.call = real
            self.card.dispatch('stop_trajectory', {})

    def test_exit_that_takes_too_long_is_not_stopped(self):
        self.start_recording()
        real = self.worker.call
        def call(method, **kw):
            out = real(method, **kw)
            return {'state': 'running'} if method == 'skills.status' else out
        self.worker.call = call
        with patch.object(teach, 'TASK_TIMEOUT_S', -4.8):
            reply = self.card.dispatch('stop_motion', {})
        self.assertIn('task_timeout:lead_through_stop_left_arm', reply['error'])
        self.assertNotIn('skills.stop', [method for method, _ in self.worker.calls])
        self.assertEqual({'left': 'lead_through'}, self.card.held)
        self.assertIsNotNone(self.gate.owner)
        self.worker.call = real
        self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])

    def test_unchecked_shoulder_links_reach_nothing_but_the_torso_they_sit_on(self):
        from arm_collision import BASE_BOXES, LIFT_BOXES, _box_distance
        from joint_contract import lift_limits
        model = self.card.collision_model
        ox, oy, oz = model.lift_origin
        low, high = lift_limits()
        boxes = list(LIFT_BOXES['head'])
        for step in range(16):
            lift = low + (high - low) * step / 15
            boxes += [tuple((x - ox, y - oy, z - oz - lift) for x, y, z in box)
                      for part in BASE_BOXES.values() for box in part]
        for side in ('left', 'right'):
            pitch, roll = (self.card.limits[j] for j in teach.ARM_JOINTS[side][:2])
            for i in range(67):
                for j in range(35):
                    angles = [pitch[0] + (pitch[1] - pitch[0]) * i / 66, roll[0] + (roll[1] - roll[0]) * j / 34] + [0.] * 5
                    for link, centre, radius in model._spheres(side, angles)[:5]:
                        self.assertLess(link, model.first_link_near_body)
                        self.assertGreaterEqual(min(_box_distance(centre, box) for box in boxes) - radius, MARGIN_M)

    def test_upper_arm_and_torso_height_count_in_the_check(self):
        model = self.card.collision_model
        start = {side: [math.radians(v) for v in hanging(side).values()] for side in ('left', 'right')}
        def left(*degrees):
            return {**start, 'left': [math.radians(v) for v in (*degrees, 0., 0., 0.)]}
        # Here the upper arm alone is within the margin of the column.
        near = left(-84., 0., -123., -105.)
        self.assertLess(model.clearances(near, -.35)[('left arm', 'column')], MARGIN_M)
        with patch.object(model, 'first_link_near_body', 3):
            self.assertGreater(model.clearances(near, -.35)[('left arm', 'column')], MARGIN_M)
        # The same way is clear with the torso up and not with it down.
        goal = left(-83., 0., -16., 41.)
        model.check_path(start, goal, .38)
        with self.assertRaisesRegex(ValueError, 'self_collision: left arm .* column'):
            model.check_path(start, goal, -.35)

    def test_clamp_spheres_enclose_the_clamp_on_both_wrists(self):
        import arm_model
        from arm_collision import ARM_SPHERES
        model = self.card.collision_model
        root = teach.ET.fromstring(URDF)
        rng = random.Random(1)
        for side in ('left', 'right'):
            for _ in range(20):
                angles = [rng.uniform(*self.card.limits[j]) for j in teach.ARM_JOINTS[side]]
                # The wrist frame straight from the URDF, independent of the model's own way.
                rot, pos = arm_model._IDENTITY, (0., 0., 0.)
                joints = []
                for name, angle in zip(teach.ARM_JOINTS[side], angles):
                    joint = root.find("joint[@name='%s']" % name)
                    xyz, rpy = ([float(v) for v in joint.find('origin').get(k).split()] for k in ('xyz', 'rpy'))
                    axis = [float(v) for v in joint.find('axis').get('xyz').split()]
                    pos = tuple(a + b for a, b in zip(pos, arm_model._mat_vec(rot, xyz)))
                    rot = arm_model._mat_mul(arm_model._mat_mul(rot, arm_model._rpy_matrix(*rpy)),
                                             arm_model._axis_rotation(axis, angle))
                    joints.append(pos)
                clamp = model._spheres(side, angles)[len(ARM_SPHERES):]
                sign = 1 if side == 'left' else -1
                corners = [(-a, sign * t, c) for a in arm_model.CLAMP_BOX[0] for c in arm_model.CLAMP_BOX[1]
                           for t in arm_model.CLAMP_BOX[2]]
                # Clamping points: drawing with wrist mesh, and the factory's own file.
                for point in corners + [(-.154, sign * .1269, .0263), (-.1415, sign * .128, .033)]:
                    at = tuple(a + b for a, b in zip(pos, arm_model._mat_vec(rot, point)))
                    # 0.01 mm: the URDF rounds its right angles to 1.5708, the model takes them as exact.
                    self.assertLessEqual(min(math.dist(at, c) - r for _, c, r in clamp), 1e-5)
                # check_path relies on no centre being farther than this from a joint.
                self.assertLessEqual(max(math.dist(j, c) for j in joints for _, c, _ in clamp), model.reach_m)

    def test_held_gate_refuses_teach_before_worker_io(self):
        self.gate.claim('lifting')
        self.worker.calls.clear()
        result = self.card.dispatch('start_trajectory', {'name':'demo','confirm_motion':True})
        self.assertEqual('error', result['state'])
        self.assertEqual('lifting', self.gate.owner)
        self.assertFalse(self.worker.calls)

    def test_stop_during_play_load_is_not_lost(self):
        loading, resume = threading.Event(), threading.Event()
        def load(name):
            loading.set()
            resume.wait(3)
            return {'state':'recorded','arms':['left'],'points':[{'left':list(HANGING)}]*2,
                    'joint_names':{'left':list(teach.ARM_JOINTS['left'])},'angle_unit':'deg',
                    'times_ms':[0,50],'point_count':2}
        self.card.store.load = load
        self.fake_playback()
        reply = self.card.dispatch('play', {'name':'demo','confirm_motion':True})
        self.assertTrue(loading.wait(1))
        with patch.object(teach, 'STOP_REPLY_S', .01):
            stopped = self.card.dispatch('stop_motion', {})
        self.assertTrue(stopped['stopping'])
        self.assertEqual(self.gate.owner, reply['action_id'])
        resume.set()
        self.assertEqual('teach_cancelled', self.wait_for(reply['action_id'])['result']['error'])
        self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])
        self.assertFalse(self.worker.moves_asked_for())
        self.assertIsNone(self.gate.owner)

    def test_slow_exit_returns_pending_then_finishes_once(self):
        self.start_recording()
        resume = threading.Event()
        real = self.card.robot.run_task
        def delayed(task):
            resume.wait(3)
            return real(task)
        self.card.robot.run_task = delayed
        with patch.object(teach, 'STOP_REPLY_S', .01):
            for action in ('stop_trajectory', 'stop_motion'):
                self.assertTrue(self.card.dispatch(action, {})['stopping'])
                self.assertIsNotNone(self.gate.owner)
        resume.set()
        self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])
        self.assertEqual(1, self.worker.tasks_asked_for().count('lead_through_stop_left_arm'))
        self.assertIsNone(self.gate.owner)

    def test_low_battery_unknown_estop_and_old_feedback_refuse_motion(self):
        real = self.worker.call
        for key, value in [('battery.latest',{'available':True,'soc_percent':40}),
                           ('estop.latest',{'estop':None,'fault':False}),
                           ('joints.latest',{'timing':{'source_stamp_ns':1},'transport':{'receive_age_s':2}})]:
            with self.subTest(key=key):
                self.worker.call = lambda method, **kw: value if method == key else real(method, **kw)
                self.assertEqual('error', self.start_recording()['status'])
                self.assertFalse(self.worker.tasks_asked_for())
                self.assertIsNone(self.gate.owner)

    def test_a_parked_chassis_is_allowed_for_teaching(self):
        real = self.worker.call

        def call(method, **kw):
            if method == 'chassis.status':
                return {'moving': False, 'mode': 'CHASSIS_MODE_PARKED', 'fault': False, 'estop': False}
            return real(method, **kw)

        self.worker.call = call
        ended = self.start_recording('parked')
        self.assertEqual('completed', ended['status'], ended)

    def test_manual_or_free_drive_chassis_is_refused(self):
        real = self.worker.call
        for mode in ('CHASSIS_MODE_MANUAL', 'CHASSIS_MODE_FREE_DRIVE', None):
            with self.subTest(mode=mode):
                def call(method, **kw):
                    if method == 'chassis.status':
                        return {'moving': False, 'mode': mode, 'fault': False, 'estop': False}
                    return real(method, **kw)

                self.worker.call = call
                result = self.start_recording('refused-' + str(mode))
                self.assertEqual('chassis_not_stationary_safe_mode', result['result']['error'])
                self.assertFalse(self.worker.tasks_asked_for())

    def test_feedback_loss_marks_incomplete_and_exits_traction(self):
        self.start_recording()
        real = self.worker.call
        failed = threading.Event()
        def call(method, **kw):
            if method == 'joints.latest' and not failed.is_set():
                failed.set()
                raise RuntimeError('feedback_lost')
            return real(method, **kw)
        self.worker.call = call
        self.assertTrue(failed.wait(1))
        deadline = time.monotonic() + 2
        while self.gate.owner and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIsNone(self.gate.owner)
        self.assertEqual('incomplete', self.store.load('pick')['state'])
        self.assertIn('lead_through_stop_left_arm', self.worker.tasks_asked_for())

    def test_charging_or_unknown_rejects_traction_even_at_full_charge(self):
        real = self.worker.call
        for flags in ({'charging':True}, {}, {'charging':None}, {'charging':0}):
            with self.subTest(flags=flags):
                def call(method, **kw):
                    if method == 'battery.latest':
                        return {'available':True, 'soc_percent':100, **flags}
                    return real(method, **kw)
                self.worker.call = call
                result = self.start_recording()
                self.assertEqual('charging_active_or_unknown', result['result']['error'])
                self.assertFalse(self.worker.tasks_asked_for())
                self.assertIsNone(self.gate.owner)

    def test_charging_during_recording_requests_exit_and_marks_incomplete(self):
        self.start_recording()
        recorder = self.card.recorder
        real = self.worker.call
        def call(method, **kw):
            if method == 'battery.latest':
                return {'available':True,'soc_percent':99,'charging':True}
            return real(method, **kw)
        self.worker.call = call
        self.assertTrue(recorder.ended.wait(3))
        self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])
        saved = self.store.load('pick')
        self.assertEqual('incomplete', saved['state'])
        self.assertIn('charging_active_or_unknown', saved['end_reason'])
        self.assertEqual(1, self.worker.tasks_asked_for().count('lead_through_stop_left_arm'))
        self.assertIsNone(self.gate.owner)

    def test_safety_loss_during_recording_exits_and_marks_incomplete(self):
        real = self.worker.call
        unsafe = threading.Event()
        def call(method, **kw):
            if method == 'estop.latest' and unsafe.is_set():
                return {'coverage_complete': False, 'fault':None, 'estop':None}
            return real(method, **kw)
        self.worker.call = call
        self.start_recording()
        recorder = self.card.recorder
        unsafe.set()
        self.assertTrue(recorder.ended.wait(3))
        self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])
        saved = self.store.load('pick')
        self.assertEqual('incomplete', saved['state'])
        self.assertIn('estop_or_fault_active_or_unknown', saved['end_reason'])
        self.assertEqual(1, self.worker.tasks_asked_for().count('lead_through_stop_left_arm'))
        self.assertIsNone(self.gate.owner)

    def test_stalled_sample_requests_exit_before_rpc_returns(self):
        real = self.worker.call
        resume, exiting = threading.Event(), threading.Event()
        def call(method, **kw):
            if method == 'joints.latest' and threading.current_thread().name == 'cruzr-teach-record':
                resume.wait(3)
            if method == 'skills.start' and kw['instruction']['actionId'] == 'lead_through_stop_left_arm':
                exiting.set()
            return real(method, **kw)
        self.worker.call = call
        self.start_recording()
        try:
            self.assertTrue(exiting.wait(1))
            self.assertIsNotNone(self.gate.owner)
        finally:
            resume.set()
        self.assertEqual('idle', self.card.dispatch('stop_motion', {})['state'])
        self.assertEqual('sampling_stalled', self.store.load('pick')['end_reason'])

    def test_real_adapter_never_sends_unprotected_playback(self):
        result = self.play_to([-75.6,-7.5,2.,0.,0.,0.,0.])
        self.assertEqual('factory_protected_playback_unverified', result['result']['error'])
        self.assertFalse(self.worker.tasks_asked_for())
        self.assertEqual('ready', self.card.dispatch('delete_trajectory', {'name':'try'})['state'])

    def test_invalid_late_point_and_start_offset_are_rejected_before_move(self):
        self.fake_playback()
        for reason in ('invalid_trajectory_time','start_pose_mismatch','joint_limit'):
            if self.store.exists('bad'):
                self.store.delete('bad')
            first = list(HANGING)
            last = list(HANGING)
            if reason == 'start_pose_mismatch':
                first[2] = 5
            if reason == 'joint_limit':
                last[-1] = 200
            self.store.save({'name':'bad','arms':['left'],'state':'recorded','recorded_at':'2026',
                             'angle_unit':'deg','joint_names':{'left':list(teach.ARM_JOINTS['left'])},
                             'point_count':3,'times_ms':[0,50,50 if reason=='invalid_trajectory_time' else 100],
                             'points':[{'left':first},{'left':[-75.6,-7.5,2.,0.,0.,0.,0.]},{'left':last}]})
            reply = self.card.dispatch('play', {'name':'bad','confirm_motion':True})
            self.assertIn(reason, self.wait_for(reply['action_id'])['result']['error'])
            self.assertFalse(self.worker.moves_asked_for())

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
        self.fake_playback()
        # A natural take: the arm hangs as the robot is switched on, and is led
        # so that the shoulder turns outwards, the other joints staying put.
        # Its way is clear, as the collision model itself says.
        start = list(HANGING)
        middle = [-75.6, -7.5, 45.0, 0.0, 0.0, 0.0, 0.0]
        end = [-75.6, -7.5, 90.0, 0.0, 0.0, 0.0, 0.0]
        self.store.save({'name': 'pick', 'arms': ['left'], 'state': 'recorded', 'end_reason': 'stopped_by_user',
                         'angle_unit':'deg', 'joint_names':{'left':list(teach.ARM_JOINTS['left'])},
                         'recorded_at': '2026-12-24T15:00:00+0800', 'duration_s': 0.25, 'point_count': 3,
                         'points': [{'left': start}, {'left': middle}, {'left': end}], 'times_ms': [0, 125, 250]})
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
        """Use two 125 ms segments so collision cases stay within model speeds."""
        middle = [(a+b)/2 for a,b in zip(HANGING, left_goal)]
        self.store.save({'name': name, 'arms': ['left'], 'state': 'recorded', 'end_reason': 'stopped_by_user',
                         'angle_unit':'deg', 'joint_names':{'left':list(teach.ARM_JOINTS['left'])},
                         'recorded_at': '2026-12-24T15:00:00+0800', 'duration_s': 0.25, 'point_count': 3,
                         'points': [{'left': list(HANGING)}, {'left': middle}, {'left': list(left_goal)}],
                         'times_ms': [0, 125, 250]})
        self.worker.moves_asked_for() and self.worker.calls.clear()
        reply = self.card.dispatch('play', {'name': name, 'confirm_motion': True})
        return self.wait_for(reply['action_id'])

    def test_inspection_uses_irregular_midpoints_and_never_touches_motion(self):
        self.gate.claim('other')
        self.card.cancel.set()
        self.worker.calls.clear()
        data = {'name':'turn', 'format_version':1, 'state':'recorded', 'recorded_at':'2026',
                'arms':['right'], 'angle_unit':'deg', 'joint_names':{'right':list(teach.ARM_JOINTS['right'])},
                'times_ms':[0,50,150], 'duration_s':.15, 'point_count':3,
                'points':[{'right':[75.6,-7.5,0,0,0,0,q]} for q in (0,1,0)]}
        self.store.save(data)
        result = self.card.dispatch('inspect_trajectory', {'name':'turn','speed':'2x'})
        report = result['report']
        self.assertEqual('R_wrist_pitch_joint', report['peak_estimated_acceleration']['joint'])
        self.assertAlmostEqual(math.radians(1600), report['peak_estimated_acceleration']['rad_s2'])
        self.assertAlmostEqual(math.radians(40), report['peak_segment_velocity']['rad_s'])
        self.assertEqual(.075, report['scaled_duration_s'])
        self.assertFalse(report['motion_authorized'])
        self.assertEqual('other', self.gate.owner)
        self.assertFalse(self.worker.calls)

    def take(self, name, points, side='left', **more):
        return {'name':name, 'state':'recorded', 'recorded_at':'2026', 'arms':[side], 'angle_unit':'deg',
                'joint_names':{side:list(teach.ARM_JOINTS[side])}, 'times_ms':[50*i for i in range(len(points))],
                'point_count':len(points), 'points':[{side:p} for p in points], **more}

    def test_recording_keeps_source_times_and_inspection_uses_them(self):
        self.start_recording()
        time.sleep(.2)
        self.card.dispatch('stop_trajectory', {})
        saved = self.store.load('pick')
        self.assertEqual(len(saved['points']), len(saved['source_times_ms']))
        self.assertEqual(0, saved['source_times_ms'][0])
        report = self.card.dispatch('inspect_trajectory', {'name':'pick'})['report']
        self.assertEqual('source_times', report['kinematics_basis'])
        points = [[*HANGING[:6], q] for q in (0, 1, 2)]
        self.store.save(self.take('uneven', points, source_times_ms=[0, 20, 100]))
        report = self.card.dispatch('inspect_trajectory', {'name':'uneven'})['report']
        self.assertAlmostEqual(math.radians(50), report['peak_segment_velocity']['rad_s'])
        for name, bad in (('short', [0, 20]), ('back', [0, 20, 20]), ('late', [5, 20, 100]), ('gap', [0, 20, 200])):
            self.store.save(self.take(name, points, source_times_ms=bad))
            self.assertEqual('invalid_trajectory_source_time',
                             self.card.dispatch('inspect_trajectory', {'name':name})['error'])

    def test_wrist_coupling_is_checked_along_the_way_and_mirrored(self):
        def ok(side, *wrist):
            before, after = ([0.] * 5 + list(w) for w in wrist)
            return teach.wrist_coupling_ok(side, before, after)
        for roll, low, high in teach.WRIST_COUPLING:
            for pitch, fine in ((low, True), (high, True), (low - .1, False), (high + .1, False)):
                self.assertEqual(fine, ok('left', (roll, pitch), (roll, pitch)), (roll, pitch))
                self.assertEqual(fine, ok('right', (roll, -pitch), (roll, -pitch)), (roll, pitch))
        self.assertFalse(ok('left', (-17, 60), (-17, 60)))  # between rows the tighter one counts
        self.assertFalse(ok('left', (15, 80), (35, 65)))  # both ends are fine, the way is not known to be
        self.assertFalse(ok('left', (58, 0), (58, 0)))
        points = [[*HANGING[:5], -40., q] for q in (33., 35.)]
        self.store.save(self.take('wrist', points))
        self.assertEqual('wrist_coupling_limit:left:point=1',
                         self.card.dispatch('inspect_trajectory', {'name':'wrist'})['error'])

    def test_inspection_rejects_inconsistent_metadata(self):
        self.worker.calls.clear()
        for key,value,error in [('format_version',2,'unsupported_trajectory_version'),
                                ('duration_s',.5,'trajectory_duration_mismatch'),
                                ('point_count',2.,'invalid_trajectory_shape')]:
            self.store.save({'name':key, 'state':'recorded', 'recorded_at':'2026','arms':['left'],
                             'angle_unit':'deg', 'joint_names':{'left':list(teach.ARM_JOINTS['left'])},
                             'times_ms':[0,50],'point_count':2,'points':[{'left':list(HANGING)}]*2,key:value})
            result = self.card.dispatch('inspect_trajectory', {'name':key})
            self.assertEqual(error, result['error'])
        self.assertFalse(self.worker.calls)

    def test_velocity_rejection_precedes_worker_io_for_either_arm(self):
        for side, speed, delta in [('left','0.25x',19), ('right','2x',10)]:
            start = list(hanging(side).values())
            end = start.copy()
            end[0] += delta
            self.store.save({'name':side,'recorded_at':'2026','arms':[side],'state':'recorded',
                             'angle_unit':'deg','joint_names':{side:list(teach.ARM_JOINTS[side])},
                             'point_count':2,'times_ms':[0,50],'points':[{side:start},{side:end}]})
            self.worker.calls.clear()
            reply = self.card.dispatch('play', {'name':side, 'speed':speed, 'confirm_motion':True})
            error = self.wait_for(reply['action_id'])['result']['error']
            self.assertEqual('joint_velocity_limit:'+teach.ARM_JOINTS[side][0]+':point=1',error)
            self.assertFalse(self.worker.calls)

    def test_invalid_urdf_speed_blocks_recording(self):
        root = teach.ET.fromstring(URDF)
        root.find("joint[@name='R_wrist_pitch_joint']/limit").set('velocity','nan')
        card = TeachCard({}, self.worker, self.gate, store=self.store, notify=self.notify,
                         urdf=teach.ET.tostring(root, encoding='unicode'))
        with self.assertRaisesRegex(TeachError,'arm_urdf_velocity_invalid:R_wrist_pitch_joint'):
            card._begin_recording({'name':'invalid'})
        self.assertFalse(self.worker.tasks_asked_for())

    def test_a_move_that_would_bring_an_arm_against_the_body_is_not_made(self):
        # Found with the collision model itself: from hanging, turning the
        # shoulder roll to 40 degrees folds the arm towards the torso, and
        # with the shoulder yaw at 90 and the elbow at -80 towards the column.
        for roll, yaw, elbow, part in ((40.0, 0.0, 0.0, 'torso'), (-7.5, 90.0, -80.0, 'column')):
            with self.subTest(roll=roll, yaw=yaw, elbow=elbow):
                latest = self.play_to([-75.6, roll, yaw, elbow, 0.0, 0.0, 0.0], name=part)
                self.assertEqual('error', latest['status'], latest)
                error = latest['result']['error']
                if roll == 40:
                    self.assertEqual('joint_limit:L_shoulder_roll_joint', error)
                    # Test the collision geometry independently of the earlier limit rejection.
                    with self.assertRaisesRegex(TeachError, 'self_collision:.*torso'):
                        self.card._check_the_way(('left',), {'left': [-75.6, roll, yaw, elbow, 0., 0., 0.]})
                else:
                    self.assertTrue(error.startswith('move_not_made:self_collision:'), error)
                    self.assertIn(part, error)
                # The arm began hanging, where the recording began, so nothing was
                # asked of the motion system at all: not a step was made towards
                # the place that is not clear.
                self.assertEqual([], self.worker.moves_asked_for(), latest)
                self.assertEqual({}, self.card.dispatch('info', {})['held'])

    def test_a_way_that_is_clear_is_made(self):
        self.fake_playback()
        latest = self.play_to([-75.6, -7.5, 90.0, 0.0, 0.0, 0.0, 0.0], name='clear')
        self.assertEqual('completed', latest['status'], latest)
        self.assertTrue(self.worker.moves_asked_for())

    def test_without_the_robot_model_no_arm_is_moved(self):
        card = TeachCard({}, self.worker, self.gate, store=self.store, notify=self.notify)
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
        self.fake_playback()
        # The motion system answers that every move succeeded, yet the arms do not move:
        # the worker is told not to carry a move through. The card reads the angles
        # back and is not to be fobbed off with the answer alone.
        self.worker.still = True
        self.play_to([-75.6, -7.5, 2., 0., 0., 0., 0.], name='far')
        self.assertEqual('error', self.card.latest['status'])
        self.assertEqual('arms_did_not_reach_the_recorded_angles', self.card.latest['result']['error'])
        self.assertEqual({}, self.card.dispatch('info', {})['held'])


class FakeFollow:
    """Stands in for the hand-guiding session on the motion board."""

    def __init__(self, urdf, start_error=None, stop_error=None, ready=True):
        self.urdf = urdf
        self.events = queue.Queue()
        self.started = None
        self.stopped = False
        self.start_error = start_error
        self.stop_error = stop_error
        self.ready = ready
        self.ended = None
        self.side = None
        self.joint = None

    def start(self, seconds, side='left', joint='all'):
        self.started = seconds
        self.side = side
        self.joint = joint
        if self.start_error is not None:
            raise self.start_error
        if self.ready:
            self.events.put({'event': 'ready', 'arm': side})

    def next_event(self, timeout=None):
        try:
            return self.events.get(timeout=timeout if timeout is not None else 0)
        except queue.Empty:
            return None

    def stop(self):
        self.stopped = True
        if self.stop_error is not None:
            raise self.stop_error
        self.ended = self.ended or {'event': 'ended', 'reason': 'stopped'}
        return self.ended

    def reason(self):
        return str((self.ended or {}).get('reason') or 'ended')

    def end(self, reason='arm_does_not_follow'):
        self.ended = {'event': 'ended', 'reason': reason}
        self.events.put(self.ended)
        self.events.put({'event': 'eof'})


class FakeBoardPlay:
    """Stands in for playback on the motion board."""

    def __init__(self, urdf, auto_end='done', start_error=None):
        self.urdf = urdf
        self.events = queue.Queue()
        self.started = None
        self.stopped = False
        self.ended = None
        self.auto_end = auto_end
        self.start_error = start_error
        self.ready = threading.Event()

    def start(self, record, share, seconds):
        self.started = (record, share, seconds)
        if self.start_error is not None:
            raise self.start_error
        self.events.put({'event': 'ready'})
        self.ready.set()
        if self.auto_end is not None:
            self.ended = {'event': 'ended', 'reason': self.auto_end}
            self.events.put(self.ended)
            self.events.put({'event': 'eof'})

    def next_event(self, timeout=None):
        try:
            return self.events.get(timeout=timeout if timeout is not None else 0)
        except queue.Empty:
            return None

    def stop(self):
        self.stopped = True
        if self.ended is None:
            self.ended = {'event': 'ended', 'reason': 'stopped'}
        return self.ended

    def reason(self):
        return str((self.ended or {}).get('reason') or 'ended')


class FakeHome:
    """Stands in for the direct home session on the motion board."""

    def __init__(self, urdf, ended='done', arms=('left',), skipped=None, ready=True, start_error=None):
        self.urdf = urdf
        self.events = queue.Queue()
        self.started = False
        self.stopped = False
        self.ended = {'event': 'ended', 'reason': ended, 'arms': list(arms),
                      'skipped': dict(skipped or {}), 'off_home_deg': {}}
        self.start_error = start_error
        if ready:
            self.events.put({'event': 'ready', 'arms': list(arms), 'skipped': dict(skipped or {})})
        self.events.put(self.ended)
        self.events.put({'event': 'eof'})

    def start(self):
        self.started = True
        if self.start_error is not None:
            raise self.start_error

    def next_event(self, timeout=None):
        try:
            return self.events.get(timeout=timeout if timeout is not None else 0)
        except queue.Empty:
            return None

    def stop(self):
        self.stopped = True
        return self.ended

    def reason(self):
        return str(self.ended.get('reason') or 'ended')


class HandGuidingTests(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.TemporaryDirectory()
        self.addCleanup(self.root.cleanup)
        self.store = TrajectoryStore(self.root.name)
        self.worker = FakeWorker({**hanging('left'), **hanging('right')})
        self.notify = Mock()
        self.gate = MotionGate()
        self.follow = None
        self.follow_args = {}

        def make(urdf):
            self.follow = FakeFollow(urdf, **self.follow_args)
            return self.follow

        self.card = TeachCard({'urdf': URDF}, self.worker, self.gate, store=self.store, notify=self.notify,
                              follower_factory=make)
        self.card.dispatch('start', {})
        # A stop that fails leaves the recorder thread saving the trajectory:
        # wait for it before the temporary folder is removed.
        self.addCleanup(self.wait_for_recorder)
        self.addCleanup(self.card.dispatch, 'stop', {})

    def wait_for_recorder(self):
        recorder = self.card.recorder
        if recorder is not None:
            recorder.ended.wait(5)

    def start(self, **args):
        params = {'name': 'drag', 'mode': 'follow', 'confirm_motion': True}
        params.update(args)
        reply = self.card.dispatch('start_trajectory', params)
        self.assertEqual('running', reply['state'], reply)
        deadline = time.time() + 5
        while self.card.active is not None and time.time() < deadline:
            time.sleep(0.02)
        return self.card.latest

    def test_the_schema_offers_the_position_control_mode(self):
        schema = CanvasCard(self.card).get_tool()['inputSchema']
        self.assertEqual(['lead_through', 'follow'], schema['properties']['mode']['enum'])
        self.assertEqual('follow', schema['properties']['mode']['default'])
        self.assertEqual('all', schema['properties']['joint']['default'])
        self.assertIn('elbow_yaw', schema['properties']['joint']['enum'])
        self.assertIn('joint', schema['x-action-params']['start_trajectory']['params'])
        self.assertIn('mode', schema['x-action-params']['start_trajectory']['params'])

    def test_one_joint_can_be_opened_for_following(self):
        latest = self.start(joint='elbow_yaw')
        self.assertEqual('completed', latest['status'], latest)
        self.assertEqual('elbow_yaw', latest['result']['joint'])
        self.assertEqual('elbow_yaw', self.follow.joint)
        self.assertEqual({'left': 'following'}, self.card.dispatch('info', {})['held'])
        stopped = self.card.dispatch('stop_trajectory', {})
        self.assertEqual('idle', stopped['state'], stopped)
        self.assertTrue(self.follow.stopped)

    def test_joint_selection_requires_a_single_arm(self):
        reply = self.card.dispatch('start_trajectory', {
            'name': 'drag', 'side': 'both', 'mode': 'follow', 'joint': 'elbow_yaw',
            'confirm_motion': True})
        deadline = time.time() + 5
        while self.card.active is not None and time.time() < deadline:
            time.sleep(0.02)
        self.assertEqual('error', self.card.latest['status'])
        self.assertEqual('joint_selection_requires_one_arm', self.card.latest['result']['error'])
        self.assertIsNone(self.follow)

    def test_joint_selection_requires_follow_mode(self):
        reply = self.card.dispatch('start_trajectory', {
            'name': 'drag', 'side': 'left', 'mode': 'lead_through', 'joint': 'elbow_yaw',
            'confirm_motion': True})
        deadline = time.time() + 5
        while self.card.active is not None and time.time() < deadline:
            time.sleep(0.02)
        self.assertEqual('error', self.card.latest['status'])
        self.assertEqual('joint_selection_requires_follow_mode', self.card.latest['result']['error'])
        self.assertIsNone(self.follow)

    def test_an_unknown_joint_is_refused(self):
        reply = self.card.dispatch('start_trajectory', {
            'name': 'drag', 'side': 'left', 'mode': 'follow', 'joint': 'elbow_sideways',
            'confirm_motion': True})
        deadline = time.time() + 5
        while self.card.active is not None and time.time() < deadline:
            time.sleep(0.02)
        self.assertEqual('error', self.card.latest['status'])
        self.assertTrue(self.card.latest['result']['error'].startswith('joint must be all'))
        self.assertIsNone(self.follow)

    def test_hand_guiding_runs_on_the_board_and_keeps_the_arm_until_it_ends(self):
        latest = self.start()
        self.assertEqual('completed', latest['status'], latest)
        self.assertEqual('position_following', latest['result']['basis'])
        self.assertEqual({'left': 'following'}, self.card.dispatch('info', {})['held'])
        self.assertEqual([], self.worker.tasks_asked_for())
        self.assertEqual(self.card.max_recording_s, self.follow.started)
        busy = self.card.dispatch('start_trajectory',
                                  {'name': 'again', 'mode': 'follow', 'confirm_motion': True})
        self.assertEqual(('error', 'arms_are_in_use:left'), (busy['state'], busy['error']))
        stopped = self.card.dispatch('stop_trajectory', {})
        self.assertEqual('idle', stopped['state'], stopped)
        self.assertTrue(self.follow.stopped)
        self.assertEqual('stopped_by_user', stopped['result']['recording']['end_reason'])
        self.assertEqual({}, self.card.dispatch('info', {})['held'])
        self.assertEqual([], self.worker.tasks_asked_for())

    def test_position_control_mode_can_follow_both_arms(self):
        latest = self.start(side='both')
        self.assertEqual('completed', latest['status'], latest)
        self.assertEqual('position_following', latest['result']['basis'])
        self.assertEqual(['left', 'right'], latest['result']['arms'])
        self.assertEqual('both', self.follow.side)
        self.assertEqual({'left': 'following', 'right': 'following'}, self.card.dispatch('info', {})['held'])
        self.assertEqual([], self.worker.tasks_asked_for())
        stopped = self.card.dispatch('stop_trajectory', {})
        self.assertEqual('idle', stopped['state'], stopped)
        self.assertTrue(self.follow.stopped)
        record = self.store.load('drag')
        self.assertEqual(['left', 'right'], record['arms'])
        self.assertEqual('stopped_by_user', record['end_reason'])
        self.assertEqual({}, self.card.dispatch('info', {})['held'])

    def test_hand_guiding_also_runs_for_the_right_arm(self):
        latest = self.start(name='drag-right', side='right')
        self.assertEqual('completed', latest['status'], latest)
        self.assertEqual('position_following', latest['result']['basis'])
        self.assertEqual({'right': 'following'}, self.card.dispatch('info', {})['held'])
        self.assertEqual('right', self.follow.side)
        self.assertEqual([], self.worker.tasks_asked_for())
        stopped = self.card.dispatch('stop_trajectory', {})
        self.assertEqual('idle', stopped['state'], stopped)
        self.assertEqual('stopped_by_user', stopped['result']['recording']['end_reason'])
        self.assertEqual(['right'], self.store.load('drag-right')['arms'])
        self.assertEqual({}, self.card.dispatch('info', {})['held'])

    def test_an_unknown_mode_is_refused_before_the_board_is_asked(self):
        latest = self.start(mode='drag')
        self.assertEqual('error', latest['status'])
        self.assertEqual('mode must be lead_through or follow', latest['result']['error'])
        self.assertIsNone(self.follow)
        self.assertIsNone(self.gate.owner)

    def test_a_session_that_ends_unasked_aborts_the_recording(self):
        self.start()
        self.follow.end('arm_does_not_follow')
        deadline = time.time() + 3
        while self.card.dispatch('info', {})['held'] and time.time() < deadline:
            time.sleep(0.02)
        self.assertEqual({}, self.card.dispatch('info', {})['held'])
        record = self.store.load('drag')
        self.assertEqual('incomplete', record['state'])
        self.assertTrue(record['end_reason'].startswith('hand_guiding_ended:arm_does_not_follow'),
                        record['end_reason'])
        self.assertTrue(self.follow.stopped)

    def test_an_end_that_cannot_be_confirmed_keeps_the_arm(self):
        self.start()
        self.follow.stop_error = board_follow.BoardFollowError('hand_guiding_stop_unconfirmed:ssh_exit:1:')
        stopped = self.card.dispatch('stop_trajectory', {})
        self.assertEqual('error', stopped['state'])
        self.assertIn('hand_guiding_stop_unconfirmed', stopped['error'])
        self.assertEqual({'left': 'following'}, self.card.dispatch('info', {})['held'])
        with self.assertRaises(ValueError):
            self.gate.claim('arm_gesture')

    def test_a_session_that_cannot_start_leaves_the_arm_free(self):
        self.follow_args = {'start_error': board_follow.BoardFollowError('board_key_missing')}
        latest = self.start()
        self.assertEqual('error', latest['status'])
        self.assertIn('hand_guiding_start_failed:board_key_missing', latest['result']['error'])
        self.assertEqual({}, self.card.dispatch('info', {})['held'])
        self.assertIsNone(self.gate.owner)

    def test_a_session_that_never_reports_ready_leaves_the_arm_free(self):
        self.follow_args = {'ready': False}
        with patch.object(teach, 'FOLLOW_READY_S', 0.15):
            latest = self.start()
        self.assertEqual('error', latest['status'])
        self.assertIn('hand_guiding_not_ready', latest['result']['error'])
        self.assertEqual({}, self.card.dispatch('info', {})['held'])
        self.assertIsNone(self.gate.owner)
        self.assertTrue(self.follow.stopped)

"""Offline acceptance for the opt-in PiPER trajectory planner card."""
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from agilex.piper.device import build_plugins
from agilex.piper.trajectory_planner import CARD, map_speed, translate, enabled
from agilex.piper.intent_control import CONTROL
from agilex.piper.user_motion import execute_target
from agilex.piper.intent_teaching import exit_teaching_and_hold
from common.vendor_runtime import DriverBundle
from test_piper_intent import IntentDriver, FastClock


def fast_execute(*args, **kwargs):
    clock = FastClock()
    return execute_target(*args, **kwargs, clock=clock.now, sleep=clock.sleep)


def fast_exit(*args, **kwargs):
    clock = FastClock()
    return exit_teaching_and_hold(*args, **kwargs, clock=clock.now, sleep=clock.sleep)


class TrajectoryPlannerTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        gate = patch.dict('os.environ', {'PIPER_MOTION_ENABLED': '1'})
        gate.start()
        self.addCleanup(gate.stop)
        self.config = {'data_dir': self.tmp.name, 'async_actions': False,
                       'trajectory_planner': {'enabled': True},
                       'intent_control': {'tcp_verified': True,
                                          'tcp_offset_mm_deg': [0, 0, 0, 0, 0, 0],
                                          'preset_joints_deg': [1, 10, -10, 0, 20, 0]}}
        self.plugins = build_plugins(self.config, 'planner_test', None)
        for plugin in self.plugins:
            self.addCleanup(plugin.stop)
        self.runtime = self.plugins[0]
        self.completion = patch.object(self.runtime, 'acp_complete', return_value=None)
        self.completion.start()
        self.addCleanup(self.completion.stop)
        self.runtime.factory = IntentDriver
        self.driver = self.runtime.connected()
        self.sdk = self.driver.arm
        self.bundle = DriverBundle(self.plugins)
        for name, function in [('execute_target', fast_execute), ('exit_teaching_and_hold', fast_exit)]:
            mock = patch('agilex.piper.unified_control.' + name, side_effect=function)
            mock.start()
            self.addCleanup(mock.stop)

    def call(self, **args):
        return self.bundle.dispatch(CARD, {'action': 'execute', **args})

    def targets(self, kind='end_pose'):
        return [call[1] for call in self.sdk.calls if call[0] == kind]

    def speeds(self):
        return [call[3] for call in self.sdk.calls if call[0] == 'mode']

    def pose_args(self, **overrides):
        values = dict(mode='run', x_mm=201, y_mm=0, z_mm=250, roll_deg=0,
                      pitch_deg=0, yaw_deg=0, speed_percent=100)
        values.update(overrides)
        return values

    def test_schema_is_opt_in_and_exposes_three_modes(self):
        tools = {tool['name']: tool for tool in self.bundle.get_all_tools()}
        self.assertIn(CARD, tools)
        card = tools[CARD]
        self.assertEqual(card['title'], '运动轨迹规划器')
        self.assertEqual(card['type'], 'actuator')
        schema = card['inputSchema']
        self.assertEqual(schema['properties']['mode']['enum'], ['reset', 'run', 'stop'])
        self.assertEqual(schema['properties']['action']['default'], 'execute')
        self.assertEqual(schema['properties']['speed_percent']['minimum'], 0)
        self.assertEqual(schema['properties']['speed_percent']['maximum'], 100)
        self.assertEqual(schema['x-completion'], {'actions': ['execute'], 'timeout': 90})
        self.assertEqual(schema['x-hooks']['on_interrupt_motion'],
                         {'action': 'execute', 'params': {'mode': 'stop'}})
        default_config = {**self.config, 'trajectory_planner': {'enabled': False}}
        default = build_plugins(default_config, 'planner_off', None)
        try:
            self.assertNotIn(CARD, {tool['name'] for tool in DriverBundle(default).get_all_tools()})
        finally:
            for plugin in default:
                plugin.stop()
        self.assertFalse(enabled(default_config))
        self.assertTrue(enabled(self.config))

    def test_speed_mapping_is_monotonic_and_bounded(self):
        self.assertEqual(map_speed(0), 1)
        self.assertEqual(map_speed(50), 5)
        self.assertEqual(map_speed(100), 10)
        self.assertEqual([map_speed(n) for n in range(101)],
                         sorted(map_speed(n) for n in range(101)))
        for bad in (-1, 101, True, 1.5, '50', None):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                map_speed(bad)

    def test_translate_is_pure_and_selects_existing_tasks(self):
        goal = self.pose_args(speed_percent=0)
        action, args = translate(self.runtime._args(CARD, 'execute', goal))
        self.assertEqual(action, 'pose')
        self.assertEqual(args['pose_mm_deg'], [201, 0, 250, 0, 0, 0])
        self.assertEqual(args['motion_mode'], 'linear')
        self.assertEqual(args['speed_percent'], 1)
        action, args = translate({'mode': 'reset', 'speed_percent': 100})
        self.assertEqual(action, 'set_joints')
        self.assertEqual(args['joints_deg'], [0.0] * 6)
        self.assertEqual(args['speed_percent'], 10)
        self.assertEqual(translate({'mode': 'stop'}), ('stop_motion', {}))

    def test_run_submits_one_linear_pose_with_mapped_speed(self):
        self.sdk.pose = (200000, 0, 250000, 0, 0, 0)
        result = self.call(**self.pose_args())
        self.assertEqual(result['state'], 'completed')
        self.assertEqual(self.targets(), [(201000, 0, 250000, 0, 0, 0)])
        self.assertEqual([call[2] for call in self.sdk.calls if call[0] == 'mode'], [2])
        self.assertEqual(self.speeds(), [10])
        self.assertEqual(result['planner']['target_pose_mm_deg'], [201, 0, 250, 0, 0, 0])
        self.assertEqual(result['planner']['delegated_action'], 'pose')

    def test_reset_ignores_pose_inputs_and_configured_preset(self):
        result = self.call(mode='reset', speed_percent=0, x_mm='not a number',
                           y_mm=float('nan'), z_mm=99999, roll_deg=None,
                           pitch_deg='', yaw_deg=180)
        self.assertEqual(result['target'], (0.,) * 6)
        self.assertEqual(self.targets('joints'), [(0,) * 6])
        self.assertEqual(self.speeds(), [1])
        self.assertEqual(result['planner']['target_joints_deg'], [0.0] * 6)
        self.assertEqual(result['planner']['speed_requested_percent'], 0)

    def test_stop_cancels_without_submitting_a_new_target(self):
        with patch.object(self.runtime, 'stop_motion',
                          return_value={'state': 'stopped', 'operation_stopping': False}) as stop:
            result = self.call(mode='stop', speed_percent=100, x_mm=123)
        stop.assert_called_once_with()
        self.assertEqual(result['state'], 'stopped')
        self.assertEqual(result['planner']['mode'], 'stop')
        self.assertEqual(self.sdk.calls, [])

    def test_invalid_inputs_are_rejected_before_any_sdk_command(self):
        cases = [
            self.pose_args(x_mm=None),
            self.pose_args(x_mm=float('nan')),
            self.pose_args(x_mm=True),
            self.pose_args(x_mm='1001'),
            self.pose_args(yaw_deg=181),
            self.pose_args(speed_percent=101),
            self.pose_args(speed_percent=-1),
            self.pose_args(speed_percent=1.5),
            self.pose_args(mode='walk'),
            {**self.pose_args(), 'unexpected': 1},
        ]
        for args in cases:
            with self.subTest(args=args):
                self.sdk.calls.clear()
                with self.assertRaises((ValueError, RuntimeError)):
                    self.call(**args)
                self.assertEqual(self.sdk.calls, [])

    def test_run_requires_calibrated_tcp_before_submission(self):
        self.runtime.config['intent_control']['tcp_verified'] = False
        with self.assertRaisesRegex(RuntimeError, 'calibrated'):
            self.call(**self.pose_args())
        self.assertEqual(self.sdk.calls, [])

    def test_lifecycle_stop_halts_only_planner_not_arm_control(self):
        result = self.bundle.dispatch(CARD, {'action': 'stop'})
        self.assertIn(CARD, self.runtime.stopped_cards)
        self.assertNotIn(CONTROL, self.runtime.stopped_cards)
        self.assertTrue(self.runtime.motion_enabled)
        self.assertEqual(result['state'], 'idle')
        # The planner can be started again without restarting Arm control.
        self.bundle.dispatch(CARD, {'action': 'start'})
        self.assertNotIn(CARD, self.runtime.stopped_cards)
        self.assertNotIn(CONTROL, self.runtime.stopped_cards)

    def test_info_is_passive(self):
        result = self.bundle.dispatch(CARD, {'action': 'info'})
        self.assertIn('snapshot', result)
        self.assertEqual(self.sdk.calls, [])

    def test_synchronous_run_is_cancelled_by_stop(self):
        # async_actions: false.  A slow run owns the runtime gate; stop from a
        # second thread must cancel it.  The gate must be held under the
        # arm_control identity, otherwise stop_motion() reports stopped while
        # leaving the in-flight trajectory running.
        started = threading.Event()
        outcome = {}

        def slow_execute(*args, **kwargs):
            started.set()
            time.sleep(.4)
            clock = FastClock()
            return execute_target(*args, **kwargs, clock=clock.now, sleep=clock.sleep)

        def run():
            try:
                outcome['result'] = self.call(**self.pose_args(speed_percent=50))
            except BaseException as exc:
                outcome['error'] = exc

        with patch('agilex.piper.unified_control.execute_target', side_effect=slow_execute):
            worker = threading.Thread(target=run)
            worker.start()
            try:
                self.assertTrue(started.wait(3))
                stop = self.call(mode='stop')
            finally:
                worker.join(5)
        self.assertTrue(stop['operation_stopping'])
        self.assertEqual(stop['state'], 'stopping')
        self.assertIn('error', outcome)
        self.assertTrue(self.runtime.cancel.is_set())


class PlannerAsyncCompletionTests(unittest.TestCase):
    """The production default (async_actions: true) must report completion as
    trajectory_planner/execute, not as the delegated arm_control action, and
    the terminal result must retain the planner mode/target metadata.
    """

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        motion = patch.dict('os.environ', {'PIPER_MOTION_ENABLED': '1'})
        motion.start()
        self.addCleanup(motion.stop)
        config = {'data_dir': self.tmp.name, 'async_actions': True,
                  'trajectory_planner': {'enabled': True},
                  'intent_control': {'tcp_verified': True,
                                     'tcp_offset_mm_deg': [0, 0, 0, 0, 0, 0]}}
        self.plugins = build_plugins(config, 'planner_async', None)
        for plugin in self.plugins:
            self.addCleanup(plugin.stop)
        self.runtime = self.plugins[0]
        self.sent = []
        self.runtime.acp_complete = lambda aid, status, result, name: self.sent.append(
            (name, aid, status, result))
        self.runtime.factory = IntentDriver
        driver = self.runtime.connected()
        self.sdk = driver.arm
        self.sdk.pose = (200000, 0, 250000, 0, 0, 0)
        # Hold the worker past the 50 ms synchronous-completion window so the
        # request genuinely enters the async ACP completion path.
        def slow_execute(*args, **kwargs):
            time.sleep(.15)
            clock = FastClock()
            return execute_target(*args, **kwargs, clock=clock.now, sleep=clock.sleep)
        mock = patch('agilex.piper.unified_control.execute_target', side_effect=slow_execute)
        mock.start()
        self.addCleanup(mock.stop)
        self.bundle = DriverBundle(self.plugins)

    def test_async_completion_identity_and_terminal_metadata(self):
        result = self.bundle.dispatch(CARD, {
            'action': 'execute', 'mode': 'run', 'x_mm': 201, 'y_mm': 0, 'z_mm': 250,
            'roll_deg': 0, 'pitch_deg': 0, 'yaw_deg': 0, 'speed_percent': 100})
        self.assertEqual(result['state'], 'running')
        self.assertTrue(result['action_id'].startswith(CARD + '_'))
        self.runtime.completions.wait(5)

        self.assertEqual(len(self.sent), 1)
        name, action_id, status, payload = self.sent[0]
        self.assertEqual(name, CARD)
        self.assertTrue(action_id.startswith(CARD + '_'))
        self.assertEqual(status, 'completed')
        self.assertEqual(payload['planner']['mode'], 'run')
        self.assertEqual(payload['planner']['delegated_action'], 'pose')
        self.assertEqual(payload['planner']['target_pose_mm_deg'], [201.0, 0.0, 250.0, 0.0, 0.0, 0.0])

        records = self.runtime.completions.snapshot()
        self.assertEqual([(r['tool'], r['action'], r['status']) for r in records],
                         [(CARD, 'execute', 'completed')])
        self.assertEqual(list(self.runtime.last_actions), [CARD])
        self.assertEqual(self.runtime.last_actions[CARD]['result']['planner']['mode'], 'run')

    def test_async_cancel_keeps_planner_identity_and_metadata(self):
        # A slower worker leaves time to issue execute(mode="stop") while the
        # shared arm task is in flight; cancellation must still be reported as
        # trajectory_planner/execute with planner metadata intact.
        with patch('agilex.piper.unified_control.execute_target',
                   side_effect=lambda *a, **k: (time.sleep(.4), fast_execute(*a, **k))[1]):
            started = self.bundle.dispatch(CARD, {
                'action': 'execute', 'mode': 'run', 'x_mm': 201, 'y_mm': 0, 'z_mm': 250,
                'roll_deg': 0, 'pitch_deg': 0, 'yaw_deg': 0, 'speed_percent': 50})
            self.assertEqual(started['state'], 'running')
            stop = self.bundle.dispatch(CARD, {'action': 'execute', 'mode': 'stop'})
            self.assertIn(stop['state'], ('stopping', 'stopped'))
            self.runtime.completions.wait(5)

        self.assertEqual(len(self.sent), 1)
        name, action_id, status, payload = self.sent[0]
        self.assertEqual(name, CARD)
        self.assertEqual(status, 'cancelled')
        self.assertEqual(payload['planner']['mode'], 'run')
        self.assertEqual(payload['planner']['delegated_action'], 'pose')
        self.assertEqual([(r['tool'], r['action'], r['status'])
                          for r in self.runtime.completions.snapshot()],
                         [(CARD, 'execute', 'cancelled')])

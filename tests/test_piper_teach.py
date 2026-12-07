"""Exercise the public Teach card with the recording SDK and no hardware."""

from dataclasses import replace
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import ANY, patch

from agilex.piper.device import build_plugins
from agilex.piper.intent_teaching import exit_teaching_and_hold
from agilex.piper.runtime import PiperRuntime
from agilex.piper.teach import TEACH, execute_target
from agilex.piper.unified_control import UnifiedControlPlugin
from common.vendor_runtime import DriverBundle
from test_piper_intent import FastClock, IntentDriver


HOME = (1, 10, -10, 0, 20, 0)


def fast_execute(*args, **kwargs):
    clock = FastClock()
    return execute_target(*args, **kwargs, clock=clock.now, sleep=clock.sleep)


class PiperTeachTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        plugins = build_plugins({'data_dir': directory.name, 'async_actions': False}, 'piper_test', None)
        self.runtime = plugins[0]
        self.runtime.factory = IntentDriver
        self.runtime.motion_enabled = True
        self.addCleanup(self.runtime.stop)
        self.bundle = DriverBundle(plugins)
        self.driver = self.runtime.connected()
        self.sdk = self.driver.arm
        self.completion = self.use(patch.object(self.runtime, 'acp_complete'))
        self.use(patch('agilex.piper.teach.execute_target', side_effect=fast_execute))
        self.use(patch('agilex.piper.teach.SAMPLE_SECONDS', .01))

    def use(self, mock):
        value = mock.start()
        self.addCleanup(mock.stop)
        return value

    def call(self, action, **args):
        return self.bundle.dispatch(TEACH, {'action': action, **args})

    def teaching(self):
        self.sdk.mode = 'TEACHING_MODE(0x2)'
        self.sdk.teach = 'START_RECORDING(0x1)'

    def create(self, *waypoints):
        self.runtime.teach._publish('test', {
            'version': 1, 'source': self.runtime.teach._source(), 'recorded_at': '2026-12-07T00:00:00+00:00',
            'points': [[i * .2, *q] for i, q in enumerate((HOME, *waypoints))],
        })

    def wait_for(self, predicate):
        deadline = time.monotonic() + 2
        while not predicate():
            if time.monotonic() > deadline:
                self.fail('Teach did not reach the expected state.')
            time.sleep(.01)

    def test_record_save_list_delete_without_motor_commands(self):
        self.runtime.motion_enabled = False
        self.teaching()
        seen = threading.Event()
        original = self.driver.get_state

        def read_state():
            state = original()
            if state.joints_deg[0] == 2:
                seen.set()
            return state

        self.use(patch.object(self.driver, 'get_state', side_effect=read_state))
        self.assertEqual(self.call('start_trajectory', trajectory='test')['state'], 'recording')
        self.assertEqual(self.call('start')['state'], 'ready')
        with self.assertRaises(RuntimeError):
            self.bundle.dispatch('arm_control', {'action': 'set_joints', 'joints_deg': HOME})
        self.sdk.raw = (2000, *self.sdk.raw[1:])
        self.assertTrue(seen.wait(2))
        result = self.call('stop_trajectory')
        self.assertEqual(result['state'], 'recorded')
        self.assertGreaterEqual(result['points'], 2)
        self.assertEqual(self.call('list_trajectories')['trajectories'][0]['trajectory'], 'test')
        with self.assertRaisesRegex(ValueError, 'already exists'):
            self.call('start_trajectory', trajectory='test')
        self.assertEqual(self.call('delete_trajectory', trajectory='test')['state'], 'deleted')
        self.assertEqual(self.call('list_trajectories')['trajectories'], [])
        self.assertEqual(self.sdk.calls, [])

    def test_wrong_mode_stale_feedback_and_stop_never_save(self):
        with self.assertRaisesRegex(RuntimeError, 'Enter drag teaching'):
            self.call('start_trajectory', trajectory='test')
        self.teaching()
        self.call('start_trajectory', trajectory='test')
        self.sdk.frozen = True
        self.wait_for(lambda: (self.call('status')['recording'] or {}).get('state') == 'failed')
        self.assertFalse(self.runtime.teach._path('test').exists())
        self.sdk.frozen = False
        self.call('start_trajectory', trajectory='test')
        self.assertTrue(self.call('stop_motion')['operation_stopping'])
        self.wait_for(lambda: (self.call('status')['recording'] or {}).get('state') == 'cancelled')
        self.assertEqual(self.call('list_trajectories')['trajectories'], [])
        self.assertEqual(self.sdk.calls, [])

    def test_preflight_checks_permission_start_pose_and_all_limits(self):
        self.create((2, *HOME[1:]), (999, *HOME[1:]))
        with self.assertRaisesRegex(ValueError, 'Confirm'):
            self.call('play', trajectory='test', workspace_clear='true')
        self.runtime.motion_enabled = False
        with self.assertRaisesRegex(RuntimeError, 'PIPER_MOTION_ENABLED=1'):
            self.call('play', trajectory='test', workspace_clear=True)
        self.runtime.motion_enabled = True
        with self.assertRaisesRegex(ValueError, 'effective joint limits'):
            self.call('play', trajectory='test', workspace_clear=True)
        self.call('delete_trajectory', trajectory='test')
        self.create((2, *HOME[1:]))
        self.sdk.raw = (10000, *self.sdk.raw[1:])
        with self.assertRaisesRegex(RuntimeError, 'expected waypoint'):
            self.call('play', trajectory='test', workspace_clear=True)
        self.assertEqual(self.sdk.calls, [])

    def test_play_checks_stored_source_and_name(self):
        self.create((2, *HOME[1:]))
        with self.assertRaisesRegex(ValueError, 'lowercase'):
            self.call('delete_trajectory', trajectory='../other')
        path = self.runtime.teach._path('test')
        record = json.loads(path.read_text(encoding='utf-8'))
        record['source']['can_interface'] = 'can1'
        path.write_text(json.dumps(record), encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'CAN adapter and interface'):
            self.call('play', trajectory='test', workspace_clear=True)
        self.assertEqual(self.sdk.calls, [])

    def test_play_uses_existing_joint_commands(self):
        self.create((2, *HOME[1:]), (3, *HOME[1:]))
        result = self.call('play', trajectory='test', workspace_clear=True)
        self.assertEqual(result['state'], 'completed')
        self.assertEqual([target[0] for kind, target, *_ in self.sdk.calls if kind == 'joints'], [2000, 3000])
        self.assertTrue(all(call[3] == 1 for call in self.sdk.calls if call[0] == 'mode'))
        self.assertEqual(self.call('status')['playback']['waypoint'], 2)

    def test_pause_resume_and_cancel_are_scoped_to_the_same_playback(self):
        for cancel in (False, True):
            with self.subTest(cancel=cancel):
                self.sdk.raw = tuple(int(q * 1000) for q in HOME)
                self.sdk.calls.clear()
                if cancel:
                    self.runtime.teach._path('test').unlink()
                self.create((2, *HOME[1:]), (3, *HOME[1:]))
                started, release = threading.Event(), threading.Event()
                self.runtime.config['async_actions'] = True
                self.addCleanup(release.set)

                def execute(driver, point, *args, **kwargs):
                    result = fast_execute(driver, point, *args, **kwargs)
                    if point[0] == 2:
                        started.set()
                        if not release.wait(2):
                            raise RuntimeError('Test waypoint was not released.')
                    return result

                with patch('agilex.piper.teach.execute_target', side_effect=execute):
                    action = self.call('play', trajectory='test', workspace_clear=True)
                    self.assertIn('action_id', action)
                    self.assertTrue(started.wait(2))
                    self.assertEqual(self.call('pause')['state'], 'pausing')
                    release.set()
                    self.wait_for(lambda: self.call('status')['playback']['state'] == 'paused')
                    self.assertEqual(len([c for c in self.sdk.calls if c[0] == 'joints']), 1)
                    if cancel:
                        self.assertTrue(self.call('stop_motion')['operation_stopping'])
                    else:
                        self.assertEqual(self.call('resume')['state'], 'playing')
                    status = 'cancelled' if cancel else 'completed'
                    self.wait_for(lambda: (self.call('status')['last_action'] or {}).get('action_id') == action['action_id'])
                    self.runtime.completions.wait()
                    self.assertEqual(self.call('status')['last_action']['status'], status)
                    self.completion.assert_called_with(action['action_id'], status, ANY, TEACH)
                    self.assertEqual(len([c for c in self.sdk.calls if c[0] == 'joints']), 1 if cancel else 2)

    def test_preview_reports_live_start_difference_without_motion_or_connecting(self):
        self.create((2, *HOME[1:]))
        self.runtime.motion_enabled = False
        matched = self.call('preview_playback', trajectory='test')
        self.assertEqual(matched['state'], 'blocked')
        self.assertTrue(matched['at_start'])
        self.assertEqual(matched['max_difference_deg'], 0)
        self.assertEqual(matched['points'], 2)
        self.sdk.raw = (1800, *self.sdk.raw[1:])
        mismatch = self.call('preview_playback', trajectory='test')
        self.assertFalse(mismatch['at_start'])
        self.assertEqual(mismatch['max_difference_deg'], .8)
        self.assertEqual(len(mismatch['blockers']), 2)
        self.sdk.frozen = True
        self.assertEqual(self.call('preview_playback', trajectory='test')['state'], 'unavailable')
        self.assertEqual(self.sdk.calls, [])
        self.runtime.disconnect()
        self.assertIn('Waiting for live arm feedback', self.call('preview_playback', trajectory='test')['reason'])
        self.assertIsNone(self.runtime.driver)

    def test_preview_still_compares_start_when_controller_reports_motion(self):
        self.create((2, *HOME[1:]))
        self.sdk.reached = False
        result = self.call('preview_playback', trajectory='test')
        self.assertTrue(result['at_start'])
        self.assertEqual(result['state'], 'blocked')
        self.assertIn('reports motion', result['blockers'][0])
        with self.assertRaisesRegex(RuntimeError, 'reports motion'):
            self.call('play', trajectory='test', workspace_clear=True)
        self.assertEqual(self.sdk.calls, [])

    def test_internal_play_cannot_bypass_workspace_confirmation(self):
        self.create((2, *HOME[1:]))
        with self.assertRaisesRegex(ValueError, 'Confirm'):
            self.runtime.dispatch_sync('play', {'_tool_name': TEACH, 'trajectory': 'test'})
        self.assertEqual(self.sdk.calls, [])
        self.assertFalse(self.runtime.gate.locked())

    def test_normal_hardware_teaching_exit_finishes_recording(self):
        self.teaching()
        self.call('start_trajectory', trajectory='test')
        self.wait_for(lambda: self.call('status')['recording']['points'] > 1)
        self.sdk.mode, self.sdk.teach = 'CAN_CTRL(0x1)', 'STOP_RECORDING(0x2)'
        self.wait_for(lambda: self.call('status')['recording']['state'] == 'recorded')
        self.assertEqual(self.call('status')['recording']['end_reason'], 'teaching_ended')
        self.assertEqual(self.call('list_trajectories')['trajectories'][0]['trajectory'], 'test')
        self.assertEqual(self.sdk.calls, [])

    def test_recording_rejects_interrupted_feedback_even_when_new_sample_is_fresh(self):
        self.teaching()
        original = self.driver.get_state

        def old_then_fresh():
            state = original()
            if not self.runtime.teach.recording:
                return replace(state, feedback_time=state.feedback_time - .1)
            return state

        self.use(patch('agilex.piper.teach.MAX_SAMPLE_GAP_SECONDS', .05))
        self.use(patch.object(self.driver, 'get_state', side_effect=old_then_fresh))
        self.call('start_trajectory', trajectory='test')
        self.wait_for(lambda: self.call('status')['recording']['state'] == 'failed')
        self.assertIn('interrupted', self.call('status')['recording']['reason'])
        self.assertFalse(self.runtime.teach._path('test').exists())

    def test_invalid_stored_timestamps_are_rejected_before_commands(self):
        self.create((2, *HOME[1:]))
        path = self.runtime.teach._path('test')
        record = json.loads(path.read_text(encoding='utf-8'))
        record['points'][1][0] = .6
        path.write_text(json.dumps(record), encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'sample times'):
            self.call('play', trajectory='test', workspace_clear=True)
        self.assertEqual(self.call('list_trajectories')['trajectories'][0]['state'], 'unavailable')
        self.assertEqual(self.sdk.calls, [])

    def test_duplicate_publication_keeps_the_first_record_and_cleans_temporary_file(self):
        self.create((2, *HOME[1:]))
        path = self.runtime.teach._path('test')
        original = path.read_bytes()
        with self.assertRaises(FileExistsError):
            self.create((3, *HOME[1:]))
        self.assertEqual(path.read_bytes(), original)
        self.assertEqual(list(path.parent.iterdir()), [path])

    def test_playback_refuses_next_target_after_permission_is_revoked(self):
        self.create((2, *HOME[1:]), (3, *HOME[1:]))

        def revoke_after_first(*args, **kwargs):
            result = fast_execute(*args, **kwargs)
            self.runtime.motion_enabled = False
            return result

        with patch('agilex.piper.teach.execute_target', side_effect=revoke_after_first):
            with self.assertRaisesRegex(RuntimeError, 'PIPER_MOTION_ENABLED=1'):
                self.call('play', trajectory='test', workspace_clear=True)
        self.assertEqual([call[1][0] for call in self.sdk.calls if call[0] == 'joints'], [2000])
        state = self.call('status')['playback']
        self.assertEqual((state['state'], state['waypoint'], state['points']), ('failed', 1, 3))



class PiperTeachDualTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        root = Path(directory.name)
        config = {'can_interface': 'can0', 'data_dir': str(root / 'left'), 'async_actions': False,
                  'teach': {'primary_side': 'left', 'secondary': {
                      'can_interface': 'can1', 'data_dir': str(root / 'right')}}}
        self.runtime = UnifiedControlPlugin(config, driver_factory=IntentDriver)
        self.runtime.motion_enabled = True
        self.addCleanup(self.runtime.stop)
        self.teach = self.runtime.teach
        self.bundle = DriverBundle([self.runtime])
        self.drivers = {side: self.teach.arms[side].connected() for side in ('left', 'right')}
        self.sdk = {side: driver.arm for side, driver in self.drivers.items()}

    def call(self, action, **args):
        return self.bundle.dispatch(TEACH, {'action': action, **args})

    def prepare(self, *right_joint_one, side='both'):
        sides = ('left', 'right') if side == 'both' else (side,)
        positions = {arm: HOME for arm in sides}
        points = [[0, *(q for arm in sides for q in positions[arm])]]
        for index, right in enumerate(right_joint_one, 1):
            target = {'left': (index + 1, *HOME[1:]), 'right': (right, *HOME[1:])}
            points.append([index * .2, *(q for arm in sides for q in target[arm])])
        self.teach._publish('pair', {'version': 2, 'recorded_at': 'now', 'points': points,
                                    'sources': {arm: self.teach._source(arm) for arm in sides}})

    def target_counts(self):
        return {side: sum(call[0] == 'joints' for call in sdk.calls) for side, sdk in self.sdk.items()}

    def wait_for_samples(self):
        deadline = time.monotonic() + 2
        while self.call('status')['recording']['points'] < 2:
            if time.monotonic() >= deadline:
                self.fail('No paired recording sample appeared.')
            time.sleep(.01)

    def test_pair_records_one_file_only_after_both_arms_enter_teaching(self):
        self.sdk['left'].mode, self.sdk['left'].teach = 'TEACHING_MODE(0x2)', 'START_RECORDING(0x1)'
        with self.assertRaisesRegex(RuntimeError, 'Waiting for: right'):
            self.call('start_trajectory', trajectory='pair')
        self.assertFalse(self.runtime.gate.locked())
        self.sdk['right'].mode, self.sdk['right'].teach = 'TEACHING_MODE(0x2)', 'START_RECORDING(0x1)'
        self.sdk['right'].raw = (2500, *self.sdk['right'].raw[1:])
        with patch('agilex.piper.teach.SAMPLE_SECONDS', .02):
            started = self.call('start_trajectory', trajectory='pair')
            self.assertEqual(started['arms'], ['left', 'right'])
            self.wait_for_samples()
            saved = self.call('stop_trajectory')
        self.assertEqual((saved['state'], saved['arms']), ('recorded', ['left', 'right']))
        record = self.teach._load(self.teach._path('pair'))
        self.assertEqual(len(record['points'][0]), 13)
        self.assertEqual((record['points'][0][1], record['points'][0][7]), (1, 2.5))
        self.assertEqual(self.call('list_trajectories')['trajectories'][0]['arms'], ['left', 'right'])
        self.assertFalse(any(sdk.calls for sdk in self.sdk.values()))

    def test_pair_preview_and_preflight_expose_right_start_difference_and_block_both(self):
        self.prepare(2)
        self.sdk['right'].raw = (2500, *self.sdk['right'].raw[1:])
        preview = self.call('preview_playback', trajectory='pair')
        self.assertEqual(preview['state'], 'blocked')
        self.assertTrue(preview['arms']['left']['at_start'])
        self.assertEqual(preview['arms']['right']['max_difference_deg'], 1.5)
        with self.assertRaisesRegex(RuntimeError, 'right arm differs'):
            self.call('play', trajectory='pair', workspace_clear=True)
        self.assertEqual(self.target_counts(), {'left': 0, 'right': 0})

    def test_pair_rejects_an_out_of_range_point_before_any_target(self):
        self.prepare(2, 999)
        with self.assertRaisesRegex(ValueError, 'effective joint limits'):
            self.call('play', trajectory='pair', workspace_clear=True)
        self.assertEqual(self.target_counts(), {'left': 0, 'right': 0})

    def test_pair_only_advances_after_both_waypoints_complete(self):
        self.prepare(3, 4)
        first = threading.Barrier(2, timeout=2)
        completed = set()
        lock = threading.Lock()

        def execute(driver, target, *args, **kwargs):
            side = next(name for name, device in self.drivers.items() if device is driver)
            initial = target[0] == (2 if side == 'left' else 3)
            if initial:
                first.wait()
            else:
                with lock:
                    self.assertEqual(completed, {'left', 'right'})
            result = fast_execute(driver, target, *args, **kwargs)
            if initial:
                with lock:
                    completed.add(side)
            return result

        with patch('agilex.piper.teach.execute_target', side_effect=execute):
            outcome = self.call('play', trajectory='pair', workspace_clear=True)
        self.assertEqual(outcome['state'], 'completed')
        self.assertEqual(outcome['arms'], ['left', 'right'])
        self.assertEqual(self.target_counts(), {'left': 2, 'right': 2})

    def test_right_only_recording_does_not_require_or_move_left(self):
        self.sdk['left'].enabled = (False,) * 6
        self.sdk['right'].mode, self.sdk['right'].teach = 'TEACHING_MODE(0x2)', 'START_RECORDING(0x1)'
        with patch('agilex.piper.teach.SAMPLE_SECONDS', .02):
            self.assertEqual(self.call('start_trajectory', trajectory='right-only', arm='right')['arms'], ['right'])
            self.wait_for_samples()
            self.assertEqual(self.call('stop_trajectory')['arms'], ['right'])
        self.prepare(2, side='right')
        self.sdk['right'].mode, self.sdk['right'].teach = 'CAN_CTRL(0x1)', 'DISABLED(0x0)'
        with patch('agilex.piper.teach.execute_target', side_effect=fast_execute):
            self.assertEqual(self.call('play', trajectory='pair', workspace_clear=True)['arms'], ['right'])
        self.assertEqual(self.target_counts(), {'left': 0, 'right': 1})

    def test_both_check_shared_stop_before_submitting_any_more_targets(self):
        self.prepare(2, 3)
        self.runtime.config['async_actions'] = True
        release = threading.Event()
        entered = threading.Barrier(3, timeout=2)
        self.addCleanup(release.set)

        def execute(driver, target, *args, **kwargs):
            entered.wait()
            if not release.wait(2):
                raise AssertionError('Test worker was not released.')
            kwargs['check_cancelled']()
            self.fail('The shared Stop did not reach a playback worker.')

        with patch('agilex.piper.teach.execute_target', side_effect=execute), \
                patch.object(self.runtime, 'acp_complete') as completion:
            action = self.call('play', trajectory='pair', workspace_clear=True)
            entered.wait()
            self.assertTrue(self.call('stop_motion')['operation_stopping'])
            release.set()
            self.runtime.completions.wait()
            completion.assert_called_once()
            self.assertEqual(completion.call_args.args[:2], (action['action_id'], 'cancelled'))
        self.assertEqual(self.target_counts(), {'left': 0, 'right': 0})

    def test_right_fault_cancels_peer_and_blocks_next_round(self):
        self.prepare(2, 3)
        release = threading.Barrier(2, timeout=2)

        def execute(driver, target, *args, **kwargs):
            release.wait()
            if driver is self.drivers['right']:
                raise RuntimeError('Right driver lost feedback')
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                kwargs['check_cancelled']()
                time.sleep(.01)
            self.fail('The first fault did not stop the other arm.')

        with patch('agilex.piper.teach.execute_target', side_effect=execute):
            with self.assertRaisesRegex(RuntimeError, 'right: Right driver lost feedback'):
                self.call('play', trajectory='pair', workspace_clear=True)
        self.assertEqual(self.target_counts(), {'left': 0, 'right': 0})
        self.assertEqual(self.call('status')['playback']['waypoint'], 0)

    def test_stationary_arm_drift_blocks_the_other_arm(self):
        self.prepare(1)
        original = self.sdk['left'].MotionCtrl_2

        def drift_during_submission(*args):
            original(*args)
            self.sdk['right'].raw = (2000, *self.sdk['right'].raw[1:])

        with patch('agilex.piper.teach.execute_target', side_effect=fast_execute), \
                patch.object(self.sdk['left'], 'MotionCtrl_2', side_effect=drift_during_submission):
            with self.assertRaisesRegex(RuntimeError, 'stationary right arm moved'):
                self.call('play', trajectory='pair', workspace_clear=True)
        self.assertEqual(self.target_counts()['right'], 0)
        self.assertNotIn(('joints', (2000, *self.sdk['left'].raw[1:])), self.sdk['left'].calls)

    def test_legacy_single_arm_trajectory_keeps_primary_binding_with_a_pair(self):
        self.teach._publish('legacy', {'version': 1, 'source': self.teach._source(), 'recorded_at': 'now',
                                      'points': [[0, *HOME], [.2, 2, *HOME[1:]]]})
        self.assertEqual(self.call('preview_playback', trajectory='legacy')['arm'], 'left')
        with patch('agilex.piper.teach.execute_target', side_effect=fast_execute):
            self.assertEqual(self.call('play', trajectory='legacy', workspace_clear=True)['arms'], ['left'])
        self.assertEqual(self.target_counts(), {'left': 1, 'right': 0})

    def test_duplicate_arm_interface_and_directory_are_rejected(self):
        for bad in ({'can_interface': 'can0'}, {'data_dir': str(self.runtime.data_dir)}):
            config = self.runtime.config
            teach = config['teach']
            with self.subTest(bad=bad), self.assertRaisesRegex(ValueError, 'distinct'):
                UnifiedControlPlugin({**config, 'teach': {
                    **teach, 'secondary': {**teach['secondary'], **bad},
                }})


    def test_stop_serializes_with_the_secondary_send_and_releases_for_next_run(self):
        self.prepare(2, side='right')
        self.runtime.config['async_actions'] = True
        final_read, release = threading.Event(), threading.Event()
        original = self.drivers['right']._raw_state
        stopped = []

        def feedback():
            calls = self.sdk['right'].calls
            if calls and calls[-1][0] == 'mode' and not final_read.is_set():
                final_read.set()
                if not release.wait(3):
                    raise RuntimeError('Test feedback wait timed out.')
            return original()

        stopper = threading.Thread(target=lambda: stopped.append(self.call('stop_motion')))
        with patch.object(self.drivers['right'], '_raw_state', side_effect=feedback), \
                patch('agilex.piper.teach.execute_target', side_effect=fast_execute), \
                patch.object(self.runtime, 'acp_complete') as completion:
            started = self.call('play', trajectory='pair', workspace_clear=True)
            try:
                self.assertTrue(final_read.wait(2))
                stopper.start()
                self.assertTrue(self.runtime.cancel.wait(2))
                self.assertTrue(stopper.is_alive())
            finally:
                release.set()
                if stopper.ident is not None:
                    stopper.join(3)
                self.runtime.completions.wait(4)
            self.assertFalse(stopper.is_alive())
            self.assertEqual(stopped[0]['state'], 'stopping')
            self.assertEqual(completion.call_args.args[:2], (started['action_id'], 'cancelled'))
            self.assertNotIn(2000, [call[1][0] for call in self.sdk['right'].calls if call[0] == 'joints'])
            self.runtime.config['async_actions'] = False
            resumed = self.call('play', trajectory='pair', workspace_clear=True)
            self.assertEqual(resumed['state'], 'completed')
            self.assertEqual(self.sdk['right'].raw[0], 2000)

    def test_last_waypoint_rechecks_both_arms_before_success(self):
        self.prepare(3)
        left_done = threading.Event()

        def execute(driver, target, *args, **kwargs):
            if driver is self.drivers['left']:
                result = fast_execute(driver, target, *args, **kwargs)
                left_done.set()
                return result
            self.assertTrue(left_done.wait(2))
            self.sdk['left'].raw = (6000, *self.sdk['left'].raw[1:])
            return fast_execute(driver, target, *args, **kwargs)

        with patch('agilex.piper.teach.execute_target', side_effect=execute):
            with self.assertRaisesRegex(RuntimeError, 'left arm differs'):
                self.call('play', trajectory='pair', workspace_clear=True)
        self.assertEqual(self.call('status')['playback']['state'], 'failed')
        self.assertEqual(self.drivers['right'].get_state().joints_deg[0], 3)

    @unittest.skipUnless(sys.platform.startswith('linux'), 'SocketCAN claims use Linux network namespaces')
    def test_same_can_cannot_be_opened_from_a_separate_data_directory(self):
        owned = self.teach.arms['right']
        other = PiperRuntime({'can_interface': 'can1',
                              'data_dir': str(owned.data_dir.parent / 'other-right')},
                             driver_factory=IntentDriver)
        self.addCleanup(other.stop)
        with patch.object(other, 'factory', side_effect=AssertionError('Duplicate SDK connection')):
            with self.assertRaisesRegex(RuntimeError, 'SocketCAN interface can1 is already owned'):
                other.connected()
        self.assertIsNone(other.driver)
        owned.disconnect()
        self.assertIsNotNone(other.connected())


    def test_check_zero_shows_both_limit_violations_while_teaching(self):
        self.runtime.motion_enabled = False
        for sdk in self.sdk.values():
            sdk.mode, sdk.teach = 'TEACHING_MODE(0x2)', 'START_RECORDING(0x1)'
        self.sdk['left'].raw = (0, 460, 27, 0, 0, 0)
        self.sdk['right'].raw = (0, -181, -729, 0, 0, 0)
        report = self.call('check_zero')
        self.assertFalse(report['motion_enabled'])
        self.assertEqual(report['arms']['left']['outside_limits'],
                         [{'joint': 3, 'actual_deg': .027, 'limits_deg': [-170., 0.]}])
        self.assertEqual(report['arms']['right']['outside_limits'],
                         [{'joint': 2, 'actual_deg': -.181, 'limits_deg': [0., 180.]}])
        self.assertFalse(report['arms']['left']['at_zero'])
        with self.assertRaisesRegex(ValueError, r'left arm J3.*0\.027'):
            self.call('start_trajectory', trajectory='out-of-range')
        self.assertFalse(any(sdk.calls for sdk in self.sdk.values()))

    def test_return_zero_only_moves_selected_arm_to_factory_zeros(self):
        self.runtime.config['intent_control'] = {'reset_joints_deg': (2, *HOME[1:])}
        tool = next(tool for tool in self.bundle.get_all_tools() if tool['name'] == TEACH)
        schema = tool['inputSchema']
        self.assertEqual(schema['properties']['zero_arm']['enum'], ['left', 'right'])
        self.assertIn('return_zero', schema['x-completion']['actions'])
        with patch('agilex.piper.teach.execute_target', side_effect=fast_execute) as execute:
            result = self.call('return_zero', zero_arm='right', workspace_clear=True)
        self.assertEqual(result, {'state': 'completed', 'arm': 'right', 'target_deg': (0.,) * 6, 'executed': True})
        self.assertEqual(self.sdk['right'].calls, [('mode', 1, 1, 1, 0), ('joints', (0,) * 6)])
        self.assertEqual(self.sdk['left'].calls, [])
        self.assertTrue(execute.call_args.kwargs['boundary_settling'])
        self.assertTrue(self.call('check_zero')['arms']['right']['at_zero'])

    def test_return_zero_holds_selected_arm_then_moves_from_stopped_teaching(self):
        sdk = self.sdk['right']
        sdk.mode, sdk.teach = 'TEACHING_MODE(0x2)', 'STOP_RECORDING(0x2)'
        start = sdk.raw
        clock = FastClock()
        with patch('agilex.piper.teach.exit_teaching_and_hold',
                   side_effect=lambda *a, **kw: exit_teaching_and_hold(*a, **kw, clock=clock.now, sleep=clock.sleep)), \
                patch('agilex.piper.teach.execute_target', side_effect=fast_execute):
            result = self.call('return_zero', zero_arm='right', workspace_clear=True)

        self.assertEqual(result['state'], 'completed')
        self.assertEqual(sdk.mode, 'CAN_CTRL(0x1)')
        self.assertEqual(sdk.calls[:3], [('firmware_query',), ('mode', 1, 1, 1, 0), ('joints', start)])
        self.assertEqual(sdk.calls[-2:], [('mode', 1, 1, 1, 0), ('joints', (0,) * 6)])
        self.assertTrue(all(call == ('joints', start) for call in sdk.calls[3:-2]))
        self.assertEqual(self.sdk['left'].calls, [])

    def test_return_zero_rejects_unsafe_requests_before_sending_commands(self):
        with self.assertRaisesRegex(ValueError, 'one arm'):
            self.call('return_zero', zero_arm='both', workspace_clear=True)
        with self.assertRaisesRegex(ValueError, 'Confirm'):
            self.call('return_zero', zero_arm='right', workspace_clear='true')
        self.runtime.motion_enabled = False
        with self.assertRaisesRegex(RuntimeError, 'PIPER_MOTION_ENABLED=1'):
            self.call('return_zero', zero_arm='right', workspace_clear=True)
        self.runtime.motion_enabled = True
        sdk = self.sdk['right']
        sdk.mode, sdk.teach = 'TEACHING_MODE(0x2)', 'START_RECORDING(0x1)'
        with self.assertRaisesRegex(RuntimeError, 'Teaching.*active'):
            self.call('return_zero', zero_arm='right', workspace_clear=True)
        sdk.teach = 'STOP_RECORDING(0x2)'
        sdk.raw = (0, -181, -729, 0, 0, 0)
        with self.assertRaisesRegex(RuntimeError, 'Joint 2.*outside'):
            self.call('return_zero', zero_arm='right', workspace_clear=True)
        self.assertFalse(any(sdk.calls for sdk in self.sdk.values()))

    def test_stop_can_cancel_right_arm_return_zero_before_submission(self):
        self.runtime.config['async_actions'] = True
        entered, release = threading.Event(), threading.Event()

        def execute(*args, **kwargs):
            entered.set()
            if not release.wait(2):
                raise RuntimeError('Test zero return was not released.')
            kwargs['check_cancelled']()
            self.fail('The stop request did not reach return-to-zero.')

        with patch('agilex.piper.teach.execute_target', side_effect=execute), \
                patch.object(self.runtime, 'acp_complete') as completion:
            action = self.call('return_zero', zero_arm='right', workspace_clear=True)
            try:
                self.assertTrue(entered.wait(2))
                self.assertTrue(self.call('stop_motion')['operation_stopping'])
            finally:
                release.set()
                self.runtime.completions.wait(3)
            completion.assert_called_once()
            self.assertEqual(completion.call_args.args[:2], (action['action_id'], 'cancelled'))
        self.assertFalse(any(sdk.calls for sdk in self.sdk.values()))

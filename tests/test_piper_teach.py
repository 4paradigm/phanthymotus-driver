"""Exercise the public Teach card with the recording SDK and no hardware."""

from dataclasses import replace
import json
import tempfile
import threading
import time
import unittest
from unittest.mock import ANY, patch

from agilex.piper.device import build_plugins
from agilex.piper.teach import TEACH, execute_target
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

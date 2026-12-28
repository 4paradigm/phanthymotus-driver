"""Saved Kuavo gestures retain recording validation, consent and ownership."""
from __future__ import annotations

import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import test_kuavo_teleop as fixtures
from common.vendor_runtime import marked_strings
from kuavo_teleop.gestures import ArmGesturePlugin


class ArmGestureTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.fixture = fixtures.TeachingCardTest()
        self.teaching, self.bundle = self.fixture.make(str(self.folder))
        # Keep saved assets isolated from the shared parent of temporary dirs.
        self.teaching.workbench.directory = self.folder / 'skills'
        self.gesture = ArmGesturePlugin(
            self.bundle, control=self.teaching.adapter.control, recorder=self.teaching.recorder,
            skills_directory=self.teaching.workbench.directory, asset_tool=self.teaching.PREFIX)
        self.bundle.plugins.append(self.gesture)
        self.addCleanup(self.teaching.stop)
        self.addCleanup(self.gesture.stop)

    def save(self, name='挥手'):
        recording = self.fixture.record(self.teaching)
        draft = self.fixture.trial(self.teaching, recording)
        saved = self.teaching.dispatch('save', {
            'draft_id': draft['id'], 'name': name, 'description': '已录制的双臂动作',
            'conditions': '路径畅通', 'effect_confirmed': True})
        self.assertIn('asset_id', saved, saved)
        return saved['asset_id']

    def call(self, action, **args):
        return self.gesture.dispatch(action, args)

    def preview(self, gesture, speed_scale=1.):
        result = self.call('preview', gesture=gesture, speed_scale=speed_scale)
        self.assertFalse(result.get('executed'), result)
        self.assertIn('preview_id', result, result)
        return result

    def play(self, selected, preview, **changes):
        args = dict(gesture=selected, speed_scale=1., preview_id=preview['preview_id'],
                    confirm=True, workspace_clear=True, take_control=True)
        args.update(changes)
        return self.call('play', **args)

    def asset_path(self, gesture):
        return self.teaching.workbench.directory / (gesture + '.json')

    def rewrite_asset(self, gesture, **changes):
        path = self.asset_path(gesture)
        asset = json.loads(path.read_text())
        asset.update(changes)
        path.write_text(json.dumps(asset, ensure_ascii=False))

    def test_saved_asset_names_form_the_menu_and_read_actions_do_not_move(self):
        ident = self.save()
        self.bundle.ros1.published.clear()
        self.assertEqual(self.call('start')['state'], 'ready')
        for action in ('info', 'list'):
            result = self.call(action)
            self.assertEqual(result['gestures'][0]['gesture'], ident)
            self.assertEqual(result['gestures'][0]['name'], '挥手')
        schema = self.gesture.get_tool()['inputSchema']
        field = schema['properties']['gesture']
        self.assertEqual(field['enum'], [ident])
        self.assertEqual(field['oneOf'], [{'const': ident, 'title': '挥手'}])
        self.assertEqual(schema['x-completion']['actions'], ['play'])
        self.assertEqual(schema['x-resource'], ['arm_l', 'arm_r'])
        self.assertEqual(schema['x-hooks']['on_interrupt_motion']['action'], 'stop')
        self.assertEqual(schema['x-hooks']['on_interrupt_all']['action'], 'stop')
        self.assertIn('confirm', schema['x-action-params']['play']['required'])
        self.assertFalse(schema['properties']['confirm']['default'])
        self.assertEqual(self.bundle.ros1.published, [])

    def test_tool_discovery_uses_cached_labels_and_list_refreshes_new_assets(self):
        first = self.save('挥手')
        self.call('list')
        second = self.save('迎宾')
        with patch('kuavo_teleop.gestures.os.scandir', side_effect=AssertionError('unexpected directory read')), \
                patch('kuavo_teleop.gestures.os.open', side_effect=AssertionError('unexpected file read')):
            for _ in range(3):
                schema = self.gesture.get_tool()['inputSchema']
                self.assertEqual(schema['properties']['gesture']['enum'], [first])
                self.assertEqual([entry['gesture'] for entry in self.call('info')['gestures']], [first])
        result = self.call('list')
        self.assertEqual({entry['gesture'] for entry in result['gestures']}, {first, second})
        self.assertEqual(set(self.gesture.get_tool()['inputSchema']['properties']['gesture']['enum']),
                         {first, second})

    def test_catalogue_refresh_caps_entries_and_returns_independent_snapshots(self):
        original = self.save()
        asset = json.loads(self.asset_path(original).read_text())
        for value in range(140):
            ident = f'{value:032x}'
            asset['id'] = ident
            self.asset_path(ident).write_text(json.dumps(asset))
        result = self.call('list')
        self.assertEqual(len(result['gestures']), 128)
        self.assertTrue(result['catalogue_truncated'])
        result['gestures'][0]['name'] = 'changed by caller'
        self.assertNotEqual(self.call('info')['gestures'][0]['name'], 'changed by caller')

    def test_catalogue_refresh_stops_after_256_directory_entries(self):
        entries = iter([SimpleNamespace(name='unrelated')] * 300)
        with patch('kuavo_teleop.gestures.os.scandir') as scan:
            scan.return_value.__enter__.return_value = entries
            result = self.call('list')
        self.assertEqual(result['gestures'], [])
        self.assertTrue(result['catalogue_truncated'])
        self.assertEqual(sum(1 for _ in entries), 44)

    def test_unavailable_dependency_is_visible_and_cannot_execute(self):
        card = ArmGesturePlugin(self.bundle)
        self.assertEqual(card.dispatch('start', {})['state'], 'ready')
        info = card.dispatch('info', {})
        self.assertFalse(info['motion_available'])
        self.assertTrue(info['dependency_error'])
        self.assertEqual(info['gestures'], [])
        for action in ('preview', 'play'):
            result = card.dispatch(action, dict(gesture='a' * 32, preview_id='missing',
                confirm=True, workspace_clear=True, take_control=True))
            self.assertEqual(result['state'], 'error')
        self.assertEqual(self.bundle.ros1.published, [])

    def test_catalogue_path_that_is_a_file_keeps_discovery_and_list_usable(self):
        invalid = self.folder / 'not_a_directory'
        invalid.write_text('not an asset directory')
        self.gesture.workbench.directory = invalid
        tool = self.gesture.get_tool()
        self.assertEqual(tool['inputSchema']['properties']['gesture'].get('enum', []), [])
        for action in ('list', 'info'):
            result = self.call(action)
            self.assertEqual(result['state'], 'ready', result)
            self.assertEqual(result['gestures'], [])
            self.assertGreater(result['rejected_assets'], 0)
        self.assertEqual(self.bundle.ros1.published, [])

    def test_preview_and_all_confirmation_rejections_send_no_motion(self):
        ident = self.save()
        self.bundle.ros1.published.clear()
        preview = self.preview(ident)
        self.assertEqual(preview['gesture'], ident)
        self.assertTrue(preview['confirmation_required'])
        self.assertFalse(preview['execution_policy']['binding_changed'])
        self.assertEqual(preview['execution_arguments']['gesture'], ident)
        self.assertFalse(preview['execution_arguments']['confirm'])
        for key in ('confirm', 'workspace_clear', 'take_control'):
            for value in (None, False, 1, 'true'):
                with self.subTest(key=key, value=value):
                    result = self.play(ident, preview, **{key: value})
                    self.assertEqual(result['state'], 'error', result)
        self.assertEqual(self.bundle.ros1.published, [])
        self.assertFalse(self.bundle.tracker.active)

    def test_preview_token_is_exact_bound_to_asset_speed_and_expiration(self):
        first, second = self.save('挥手'), self.save('迎宾')
        preview = self.preview(first)
        self.bundle.ros1.published.clear()
        for changes in ({'gesture': second}, {'speed_scale': 2.}, {'preview_id': 'wrong'}):
            result = self.play(first, preview, **changes)
            self.assertEqual(result['state'], 'error', result)
        with patch('kuavo_teleop.teaching.time.monotonic', return_value=time.monotonic() + 61.):
            result = self.play(first, preview)
        self.assertEqual(result['state'], 'error', result)
        self.assertEqual(self.bundle.ros1.published, [])

    def test_trial_preview_from_teaching_cannot_authorize_arm_gesture(self):
        ident = self.save()
        asset = json.loads(self.asset_path(ident).read_text())
        draft = self.teaching.dispatch('new', {'filename': asset['recording']['filename']})
        trial_preview = self.teaching.dispatch('trial', {'draft_id': draft['id']})
        self.bundle.ros1.published.clear()
        result = self.play(ident, trial_preview)
        self.assertEqual(result['state'], 'error', result)
        self.assertEqual(self.bundle.ros1.published, [])

    def test_unverified_assets_are_not_offered_and_cannot_be_previewed(self):
        ident = self.save()
        path = self.asset_path(ident)
        original = path.read_text()
        for changes in ({'effect_confirmed': False}, {'effect_confirmed': 1},
                        {'trial': {'status': 'error'}}, {'trial': {}}):
            with self.subTest(changes=changes):
                path.write_text(original)
                self.rewrite_asset(ident, **changes)
                self.assertEqual(self.call('list')['gestures'], [])
                self.assertEqual(self.call('preview', gesture=ident)['state'], 'error')
        self.assertFalse(self.gesture.playing())

    def test_recording_modification_after_preview_is_rejected(self):
        ident = self.save()
        preview = self.preview(ident)
        asset = json.loads(self.asset_path(ident).read_text())
        recording = self.folder / asset['recording']['filename']
        recording.write_text(recording.read_text().replace('0.01', '0.02'))
        self.bundle.ros1.published.clear()
        result = self.play(ident, preview)
        self.assertEqual(result['state'], 'error', result)
        self.assertIn('changed', result['error'])
        self.assertEqual(self.bundle.ros1.published, [])

    def test_conditions_changed_after_preview_require_a_new_preview(self):
        ident = self.save()
        preview = self.preview(ident)
        path = self.asset_path(ident)
        asset = json.loads(path.read_text())
        asset['metadata']['conditions'] = '仅在工作台前，手臂活动范围清空时运行'
        path.write_text(json.dumps(asset, ensure_ascii=False))
        self.bundle.ros1.published.clear()
        with patch.object(self.gesture.adapter.control._executor, 'prepare') as prepare:
            result = self.play(ident, preview)
            prepare.assert_not_called()
        self.assertEqual(result['state'], 'error', result)
        self.assertIn('teaching_preview_mismatch_or_expired', result['error'])
        self.assertEqual(self.bundle.ros1.published, [])
        self.assertFalse(self.gesture.playing())

    def test_symlinked_assets_and_paths_are_rejected(self):
        ident = self.save()
        path = self.asset_path(ident)
        outside = self.folder / 'outside.json'
        outside.write_bytes(path.read_bytes())
        path.unlink()
        path.symlink_to(outside)
        self.bundle.ros1.published.clear()
        self.assertEqual(self.call('list')['gestures'], [])
        for value in (ident, '../outside.json', str(outside), ident + '.json/other'):
            result = self.call('preview', gesture=value)
            self.assertEqual(result['state'], 'error', result)
        self.assertEqual(self.bundle.ros1.published, [])

    def test_real_player_completes_under_the_gesture_owner_and_response_gate(self):
        ident = self.save()
        self.bundle.tracker.finished.clear()
        preview = self.preview(ident, 2.)
        result = self.play(ident, preview, speed_scale=2.)
        self.assertEqual(result['state'], 'running', result)
        aid = result['action_id']
        self.assertEqual(marked_strings(result), [aid])
        self.gesture.adapter.player._thread.join(.15)
        self.assertTrue(self.gesture.playing())
        self.assertFalse([event for event in self.bundle.tracker.finished if event[2] == 'arm_gesture'])
        self.gesture.response_sent(aid)
        self.gesture.adapter.player._thread.join(2.)
        status = self.call('info')['playback']
        self.assertEqual(status['status'], 'completed', status)
        self.assertEqual(status['speed_scale'], 2.)
        self.assertFalse(self.bundle.tracker.active)
        arms = [event for event in self.bundle.tracker.finished
                if event[0] == 'arms' and event[2] == 'arm_gesture']
        self.assertEqual(len(arms), 1)
        self.assertEqual(str(arms[0][1]), str(aid))
        self.assertEqual(arms[0][2:4], ('arm_gesture', 'completed'))

    def test_active_gesture_is_busy_for_teaching_and_teleop_and_can_be_cancelled(self):
        ident = self.save()
        player = self.gesture.adapter.player
        entered = threading.Event()
        wait = player._stop.wait

        def hold_step(timeout):
            if timeout == 1 / 60:
                entered.set()
                return wait(2.)
            return wait(timeout)

        with patch.object(player._stop, 'wait', side_effect=hold_step):
            result = self.play(ident, self.preview(ident))
            self.assertEqual(result['state'], 'running', result)
            self.assertTrue(entered.wait(1.))
            self.assertTrue(self.teaching.adapter.info()['busy'])
            before = len(self.bundle.ros1.published)
            refused = self.teaching.adapter.control.dispatch('record_start', {})
            self.assertEqual(refused['state'], 'error', refused)
            self.assertEqual(len(self.bundle.ros1.published), before)
            hook_action = self.gesture.get_tool()['inputSchema']['x-hooks']['on_interrupt_motion']['action']
            reply = self.call(hook_action)
            self.assertEqual(reply['state'], 'idle', reply)
        player._thread.join(2.)
        self.assertFalse(self.gesture.playing())
        arms = [event for event in self.bundle.tracker.finished if event[0] == 'arms'][-1]
        self.assertEqual(arms[2:4], ('arm_gesture', 'cancelled'))

    def test_worker_start_failure_releases_reservations_without_an_action_reply(self):
        ident = self.save()
        preview = self.preview(ident)
        self.bundle.ros1.published.clear()
        with patch.object(threading.Thread, 'start', side_effect=RuntimeError('worker unavailable')):
            reply = self.play(ident, preview)
        self.assertEqual(reply['state'], 'error', reply)
        self.assertNotIn('action_id', reply)
        self.assertFalse(self.gesture.playing())
        self.assertFalse(self.bundle.tracker.active)
        for topic, _, payload in self.bundle.ros1.published:
            if topic == '/kuavo_arm_traj':
                self.assertTrue(all(value == 0 for value in payload['position']))

    def test_cancel_during_preparation_prevents_playback(self):
        ident = self.save()
        preview = self.preview(ident)
        self.bundle.ros1.published.clear()
        with patch.object(self.gesture.adapter.control._executor, 'prepare',
                          side_effect=lambda: self.call('cancel')):
            reply = self.play(ident, preview)
        self.assertEqual(reply['state'], 'error', reply)
        self.assertNotIn('action_id', reply)
        self.assertFalse(self.gesture.playing())
        self.assertFalse(self.bundle.tracker.active)
        self.assertEqual(self.bundle.ros1.published, [])

    def test_concurrent_cancels_invalidate_an_inflight_preview_without_losing_a_generation(self):
        ident = self.save()
        adapter = self.gesture.adapter
        initial_epoch = adapter.execution_context()[0]
        entered, release = threading.Event(), threading.Event()
        simultaneous = threading.Barrier(3)
        snapshots, preview_results, cancel_results = [0], [], []
        snapshot = adapter._recording_snapshot

        def blocked_validation(filename):
            snapshots[0] += 1
            # The first read belongs to the asset check. The second belongs to
            # adapter.play, after it has captured its cancellation generation.
            if snapshots[0] == 2:
                entered.set()
                if not release.wait(2.):
                    raise TimeoutError('test did not release recording validation')
            return snapshot(filename)

        def cancel():
            simultaneous.wait(1.)
            cancel_results.append(self.call('cancel'))

        self.bundle.ros1.published.clear()
        preview_thread = threading.Thread(target=lambda: preview_results.append(
            self.call('preview', gesture=ident)))
        cancellations = [threading.Thread(target=cancel) for _ in range(2)]
        with patch.object(adapter, '_recording_snapshot', side_effect=blocked_validation):
            preview_thread.start()
            try:
                self.assertTrue(entered.wait(1.))
                for thread in cancellations:
                    thread.start()
                simultaneous.wait(1.)
                for thread in cancellations:
                    thread.join(.5)
                self.assertFalse(any(thread.is_alive() for thread in cancellations))
                self.assertEqual([reply['state'] for reply in cancel_results], ['idle', 'idle'])
                self.assertEqual(adapter.execution_context()[0], initial_epoch + 2)
                self.assertTrue(adapter.player._stop.is_set())
            finally:
                release.set()
                preview_thread.join(2.)
                for thread in cancellations:
                    if thread.ident is not None:
                        thread.join(2.)
        self.assertFalse(preview_thread.is_alive())
        self.assertEqual(preview_results[0]['state'], 'error', preview_results)
        self.assertIn('playback_cancelled_before_start', preview_results[0]['error'])
        self.assertNotIn('preview_id', preview_results[0])
        self.assertEqual(self.bundle.ros1.published, [])

    def test_cross_thread_cancel_marks_blocked_prepare_before_it_can_send_motion(self):
        ident = self.save()
        preview = self.preview(ident)
        adapter = self.gesture.adapter
        initial_epoch = adapter.execution_context()[0]
        entered, release = threading.Event(), threading.Event()
        play_results, cancel_results = [], []

        def blocked_prepare():
            entered.set()
            if not release.wait(2.):
                raise TimeoutError('test did not release BaseArm preparation')

        play_thread = threading.Thread(target=lambda: play_results.append(self.play(ident, preview)))
        cancel_thread = threading.Thread(target=lambda: cancel_results.append(self.call('cancel')))
        self.bundle.ros1.published.clear()
        with patch.object(adapter.control._executor, 'prepare', side_effect=blocked_prepare):
            play_thread.start()
            try:
                self.assertTrue(entered.wait(1.))
                cancel_thread.start()
                self.assertTrue(adapter.player._stop.wait(.5), 'cancel waited for the prepare lock')
                self.assertEqual(adapter.execution_context()[0], initial_epoch + 1)
                self.assertTrue(play_thread.is_alive())
                self.assertEqual(self.bundle.ros1.published, [])
            finally:
                release.set()
                play_thread.join(2.)
                if cancel_thread.ident is not None:
                    cancel_thread.join(2.)
        self.assertFalse(play_thread.is_alive())
        self.assertFalse(cancel_thread.is_alive())
        self.assertEqual(play_results[0]['state'], 'error', play_results)
        self.assertIn('playback_cancelled_before_start', play_results[0]['error'])
        self.assertEqual(cancel_results[0]['state'], 'idle', cancel_results)
        self.assertFalse(self.bundle.tracker.active)
        self.assertEqual(self.bundle.ros1.published, [])

    def test_idle_cancel_does_not_stop_an_unrelated_teleop_recording(self):
        self.teaching.recorder.start({})
        control = self.teaching.adapter.control
        with patch.object(control, 'stop', wraps=control.stop) as stop:
            for action in ('cancel', 'stop'):
                self.assertEqual(self.call(action)['state'], 'idle')
            stop.assert_not_called()
            self.assertTrue(self.teaching.recorder.status()['recording'])
        self.teaching.recorder.stop()

    def test_preview_mode_and_invalid_speed_cannot_prepare_motion(self):
        ident = self.save()
        control = self.gesture.adapter.control
        self.bundle.ros1.published.clear()
        with patch.object(control._executor, 'prepare') as prepare:
            for value in (True, None, '2', .49, 2.01, float('nan')):
                result = self.call('preview', gesture=ident, speed_scale=value)
                self.assertEqual(result['state'], 'error', result)
            control.mode = 'preview'
            result = self.call('preview', gesture=ident)
            self.assertEqual(result['state'], 'error', result)
            prepare.assert_not_called()
        self.assertEqual(self.bundle.ros1.published, [])


if __name__ == '__main__':
    unittest.main()

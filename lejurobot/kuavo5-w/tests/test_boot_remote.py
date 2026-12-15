import json
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path
from unittest.mock import patch

from boot_remote import BootRemote
from host import bootstrap_remote
from test_controlled_spatial import Bundle, Client, wait


class ControllerBootLoggingTests(unittest.TestCase):
    def test_controller_boot_provisions_and_installs_logsafe_before_loop(self):
        self.assertIn(('[invalid URL]', '[invalid URL]'), bootstrap_remote.OWNED['controller'])
        root = Path(__file__).resolve().parents[1] / 'host'
        src = (root / 'controller_boot.py').read_text()
        self.assertIn('import logsafe', src)
        self.assertIn('logsafe.install()', src)
        calls = []
        fake_logsafe = types.SimpleNamespace(install=lambda: calls.append('install'))
        fake_rospy = types.SimpleNamespace(
            init_node=lambda *a, **kw: calls.append('init_node'),
            is_shutdown=lambda: True,
            loginfo=lambda *a, **kw: None,
            logwarn=lambda *a, **kw: None,
        )
        with patch.dict(sys.modules, {'logsafe': fake_logsafe, 'rospy': fake_rospy}):
            ns = {}
            exec(compile(src, str(root / 'controller_boot.py'), 'exec'), ns)
            with patch.object(ns['time'], 'sleep', lambda _s: None):
                ns['main']()
        self.assertEqual(calls[:2], ['install', 'init_node'])


class FakeBridge:
    def __init__(self, ready=True, err=None, owner='remote_control'):
        self.ready, self.err, self.owner = ready, err, owner
        self.calls = []

    def ensure(self, owner='remote_control', **kw):
        self.calls.append((owner, kw))
        if self.err:
            raise RuntimeError(self.err)
        return {'state': 'ready' if self.ready else 'error', 'owner': owner}

    def status(self):
        return {'state': 'ready' if self.ready else 'error', 'owner': self.owner}


class BootRemoteTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.permit = Path([invalid URL]) / 'boot_permit.json'
        self.ctrl_permit = Path([invalid URL]) / 'ctrl_permit.json'

    def _make(self, *, client=None, bridge=None, bundle=None, probe_state=None,
              boot_id='boot-1', ctrl_boot_id='ctrl-1', preflight=None,
              prepare_result=None, handoff_result=None, **kw):
        b = bundle or Bundle()
        c = client or Client()
        if preflight is not None:
            c.preflight_result = preflight
        if prepare_result is not None:
            c.prepare_result = prepare_result
        if handoff_result is not None:
            c.handoff_result = handoff_result
        br = bridge or FakeBridge()
        if probe_state is not None:
            b.probe_state = probe_state
        mod = BootRemote(
            b, c, br,
            permit_path=kw.pop('permit_path', self.permit),
            controller_permit_path=kw.pop('controller_permit_path', self.ctrl_permit),
            boot_id_fn=lambda: boot_id,
            controller_boot_id_fn=lambda: ctrl_boot_id,
            retry_interval_s=kw.pop('retry_interval_s', 0.01),
            window_s=kw.pop('window_s', 0.2),
            **kw,
        )
        return mod, b, c, br

    def test_permit_lifecycle_and_retrigger(self):
        mod, b, c, br = self._make()
        self.assertEqual(mod.status()['state'], 'pending')
        res = [invalid URL]_once()
        self.assertEqual(res['state'], 'ready')
        self.assertEqual(res['bridge']['state'], 'ready')
        self.assertEqual(br.calls[-1][0], 'remote_control')
        self.assertTrue(br.calls[-1][1].get('verify_zero_velocity', True))
        self.assertIn('motion_music', res)
        self.assertIn('standby_voice', res)
        self.assertIn('ready', json.dumps(mod.status()))
        self.assertEqual(mod.status()['state'], 'ready')
        self.assertEqual(json.loads([invalid URL]_text())['boot_id'], 'boot-1')
        self.assertEqual(json.loads(self.ctrl_permit.read_text())['boot_id'], 'ctrl-1')
        self.assertEqual(self.permit.stat().st_mode & 0o077, 0)
        self.assertEqual([p for p in Path([invalid URL]).iterdir() if p.suffix == '.tmp'], [])

        c.calls.clear()
        br.calls.clear()
        self.assertEqual([invalid URL]_once()['state'], 'already_completed')
        self.assertEqual(c.calls, [])
        self.assertEqual(br.calls, [])

        mod_restart, _, _, br_down = self._make(bridge=FakeBridge(ready=False))
        self.assertEqual(mod_restart.run_once()['state'], 'ready')
        self.assertGreaterEqual(len(br_down.calls), 1)

        mod_host, _, _, _ = self._make(boot_id='boot-2', ctrl_boot_id='ctrl-1')
        self.assertEqual(mod_host.run_once()['state'], 'ready')
        self.assertEqual(json.loads([invalid URL]_text())['boot_id'], 'boot-2')

        mod_ctrl, _, _, _ = self._make(boot_id='boot-2', ctrl_boot_id='ctrl-2')
        self.assertEqual(mod_ctrl.run_once()['state'], 'ready')
        self.assertEqual(json.loads(self.ctrl_permit.read_text())['boot_id'], 'ctrl-2')

    def test_permit_edge_cases(self):
        nested = Path([invalid URL]) / 'sub' / 'dir' / 'permit.json'
        mod, _, _, _ = self._make(permit_path=nested)
        self.assertEqual([invalid URL]_once()['state'], 'ready')
        self.assertTrue(nested.exists())

        self.permit.write_text(json.dumps({'boot_id': 'boot-1'}))
        self.ctrl_permit.write_text(json.dumps({'boot_id': 'ctrl-old'}))
        mod, _, _, _ = self._make(
            boot_id='boot-1', ctrl_boot_id='ctrl-new',
            prepare_result={'success': False, 'error_code': 'native_navigation_release_rejected'},
        )
        self.assertEqual([invalid URL]_once()['state'], 'error')
        self.assertEqual(json.loads(self.ctrl_permit.read_text())['boot_id'], 'ctrl-old')

        self.permit.write_text('{bad json')
        self.assertEqual(self._make()[0].run_once()['state'], 'error')

        self.permit.unlink()
        target = Path([invalid URL]) / 'real.json'
        target.write_text('{}')
        self.ctrl_permit.unlink()
        self.ctrl_permit.symlink_to(target)
        self.assertEqual(self._make()[0].run_once()['state'], 'error')

        ro = Path([invalid URL]) / 'ro'
        ro.mkdir()
        ro.chmod(0o500)
        self.addCleanup(lambda: ro.chmod(0o700))
        self.assertEqual(self._make(permit_path=ro / 'permit.json')[0].run_once()['state'], 'error')

    def test_invalid_boot_ids_fail_closed(self):
        for name, kw in [
            ('empty_host', {'boot_id': ''}),
            ('whitespace_host', {'boot_id': '   '}),
            ('none_host', {'boot_id': None}),
            ('empty_ctrl', {'ctrl_boot_id': ''}),
        ]:
            with self.subTest(case=name):
                self.assertEqual(self._make(**kw)[0].run_once()['state'], 'error')
        mod, _, _, _ = self._make(window_s=0.05)
        mod.boot_id_fn = lambda: (_ for _ in ()).throw(OSError('no_boot_id'))
        self.assertEqual([invalid URL]_once()['state'], 'error')

    def test_handoff_ordering_and_modes(self):
        events = []
        b = Bundle()
        b.probe_state = {'ready': True, 'mode': 1, 'paused': True}
        b.on_mode = lambda m: events.append(('mode', m))
        b.on_resume = lambda: events.append('resume')
        c = Client()
        orig_native = c.native
        def traced_native(op, *a, **kw):
            if op in ('remote_preflight', 'remote_ready'):
                events.append(op)
            return orig_native(op, *a, **kw)
        c.native = traced_native
        br = FakeBridge()
        orig_ensure = br.ensure
        def traced_ensure(*a, **kw):
            events.append('bridge')
            return orig_ensure(*a, **kw)
        br.ensure = traced_ensure
        mod, _, _, _ = self._make(bundle=b, client=c, bridge=br)
        self.assertEqual([invalid URL]_once()['state'], 'ready')
        self.assertEqual(events, ['remote_preflight', ('mode', 3), 'bridge', 'remote_ready', 'resume'])

        for label, preflight in [
            ('manual_hot', {'state': {'is_enable': True, 'running_mode': 'MANUAL', 'software_estop': False}, 'active_task': False}),
            ('auto_estop', {'state': {'is_enable': True, 'running_mode': 'AUTO', 'software_estop': True}, 'active_task': False}),
            ('manual_estop', {'state': {'is_enable': True, 'running_mode': 'MANUAL', 'software_estop': True}, 'active_task': False}),
        ]:
            with self.subTest(mode=label):
                mod, _, _, _ = self._make(permit_path=Path([invalid URL]) / f'{label}.json', preflight=preflight)
                self.assertEqual([invalid URL]_once()['state'], 'ready')

        for hot in (True, False):
            with self.subTest(hot_handoff=hot):
                mod, _, _, _ = self._make(
                    permit_path=Path([invalid URL]) / f'hot_{hot}.json',
                    prepare_result={'success': True, 'stationary': True, 'software_estop': False, 'hot_handoff': hot},
                )
                res = [invalid URL]_once()
                self.assertEqual(res['state'], 'ready')
                self.assertEqual(res.get('hot_handoff'), hot)

        mod_u, _, _, _ = self._make(permit_path=Path([invalid URL]) / 'upper.json', target_owner='upper_mpc')
        self.assertEqual(mod_u.run_once()['state'], 'ready')

    def test_transient_read_retries_and_window(self):
        mod, _, c, _ = self._make(permit_path=Path([invalid URL]) / 'r1.json')
        c.preflight_seq = [
            {'state': {'is_enable': False, 'running_mode': 'AUTO'}, 'active_task': False},
            {'state': {'is_enable': True, 'running_mode': 'AUTO'}, 'active_task': False},
        ]
        self.assertEqual([invalid URL]_once()['state'], 'ready')

        mod, _, c, _ = self._make(permit_path=Path([invalid URL]) / 'r2.json')
        c.preflight_seq = [RuntimeError('ssh_timeout'), {'state': {'is_enable': True, 'running_mode': 'AUTO'}, 'active_task': False}]
        self.assertEqual([invalid URL]_once()['state'], 'ready')

        mod, b, _, _ = self._make(permit_path=Path([invalid URL]) / 'r3.json')
        b.probe_seq = [{'ready': False}, {'ready': True, 'mode': 3}]
        self.assertEqual([invalid URL]_once()['state'], 'ready')

        ids = iter([RuntimeError('ctrl_ssh_down'), 'ctrl-1'])
        mod, _, _, _ = self._make(permit_path=Path([invalid URL]) / 'r4.json')
        def get_ctrl():
            val = next(ids)
            if isinstance(val, Exception):
                raise val
            return val
        mod.controller_boot_id_fn = get_ctrl
        self.assertEqual([invalid URL]_once()['state'], 'ready')

        mod, _, c, br = self._make(window_s=0.06, retry_interval_s=0.01)
        c.preflight_err = RuntimeError('ssh_timeout')
        self.assertEqual([invalid URL]_once()['state'], 'error')
        self.assertGreaterEqual(c.preflight_calls, 2)
        self.assertEqual(br.calls, [])

        for label, pf, allowed in [
            ('empty', {}, ('error',)),
            ('unknown_mode', {'state': {'is_enable': True, 'running_mode': 'UNKNOWN'}, 'active_task': False}, ('blocked',)),
            ('bad_bool', {'state': {'is_enable': 'yes', 'running_mode': 'AUTO'}, 'active_task': False}, ('blocked', 'error')),
        ]:
            with self.subTest(preflight=label):
                self.assertIn(self._make(window_s=0.04, preflight=pf)[0].run_once()['state'], allowed)

    def test_deferrals_locking_and_disabled(self):
        for attr in ('busy', 'keyboard_active', 'navigation_active'):
            with self.subTest(defer=attr):
                b = Bundle()
                if attr == 'busy':
                    b.tracker.busy = True
                else:
                    setattr(b, attr, True)
                mod, _, _, _ = self._make(bundle=b, window_s=0.04)
                self.assertEqual([invalid URL]_once()['state'], 'deferred')
                self.assertFalse(self.permit.exists())

        b = Bundle()
        acquired = []
        orig_lock = b.tracker.lock
        class TrackedLock:
            def __enter__(self):
                acquired.append('enter')
                return orig_lock.__enter__()
            def __exit__(self, *a):
                acquired.append('exit')
                return orig_lock.__exit__(*a)
        b.tracker.lock = TrackedLock()
        self.assertEqual(self._make(bundle=b)[0].run_once()['state'], 'ready')
        self.assertIn('enter', acquired)

        mod_dis, _, c_dis, br_dis = self._make(enabled=False)
        self.assertEqual(mod_dis.run_once()['state'], 'disabled')
        self.assertEqual(c_dis.calls, [])
        self.assertEqual(br_dis.calls, [])

    def test_non_blocking_audio_and_write_no_replay_and_recovery(self):
        for attr in ('motion_music_err', 'standby_voice_err'):
            with self.subTest(audio=attr):
                c = Client()
                setattr(c, attr, RuntimeError('unavailable'))
                mod, _, _, _ = self._make(permit_path=Path([invalid URL]) / f'{attr}.json', client=c)
                self.assertEqual([invalid URL]_once()['state'], 'ready')

        mod, _, c, _ = self._make(
            boot_id='boot-1',
            prepare_result={'success': False, 'stage': 'select_velocity_source',
                            'error_code': 'native_velocity_mux_unavailable', 'delivery_uncertain': True},
        )
        res = [invalid URL]_once()
        self.assertEqual(res['state'], 'error')
        self.assertEqual(res['stage'], 'select_velocity_source')
        self.assertTrue(res.get('delivery_uncertain'))
        self.assertEqual(c.prepare_calls, 1)

        c.prepare_result = {'success': True, 'stationary': True, 'software_estop': False}
        self.assertEqual([invalid URL]_once()['state'], 'error')
        self.assertEqual(c.prepare_calls, 1)
        self.assertEqual(mod.recover()['state'], 'ready')

        self.assertEqual(self._make(boot_id='boot-2')[0].run_once()['state'], 'ready')

        for label, pf in [
            ('estop', {'state': {'is_enable': True, 'estop_button': True, 'running_mode': 'AUTO'}, 'active_task': False}),
            ('active_task', {'state': {'is_enable': True, 'running_mode': 'AUTO'}, 'active_task': True}),
        ]:
            with self.subTest(recover_block=label):
                self.assertEqual(self._make(preflight=pf)[0].recover()['state'], 'blocked')

    def test_concurrency_background_start_stop_and_wait(self):
        mod, _, _, _ = self._make()
        results = []
        t1 = threading.Thread(target=lambda: results.append([invalid URL]_once()))
        t2 = threading.Thread(target=lambda: results.append([invalid URL]_once()))
        t1.start(); t2.start(); t1.join(); t2.join()
        self.assertEqual(sorted(r['state'] for r in results), ['already_completed', 'ready'])

        mod2, _, c2, _ = self._make(permit_path=Path([invalid URL]) / 'bg.json')
        mod2.start()
        mod2.start()
        wait(lambda: mod2.status()['state'] == 'ready')
        self.assertEqual(c2.prepare_calls, 1)
        t0 = time.monotonic()
        self.assertEqual(mod2.wait_ready(timeout_s=1.0)['state'], 'ready')
        self.assertLess(time.monotonic() - t0, 0.5)

        mod3, _, c3, _ = self._make(window_s=2.0)
        c3.preflight_err = RuntimeError('ssh_timeout')
        mod3.start()
        self.assertNotEqual(mod3.wait_ready(timeout_s=0.03)['state'], 'ready')
        mod3.stop()
        wait(lambda: not [invalid URL]_running())
        self.assertIn([invalid URL]_once()['state'], ('stopped', 'error'))


class HandoffFailureMatrixTests(unittest.TestCase):
    def test_failure_matrix_never_writes_permit_or_resumes(self):
        cases = [
            ('preflight_ssh', {'preflight_err': RuntimeError('ssh_timeout')}, 'error', None),
            ('estop', {'preflight': {'state': {'is_enable': True, 'estop_button': True, 'running_mode': 'AUTO'}, 'active_task': False}}, 'blocked', 'estop'),
            ('bumper', {'preflight': {'state': {'is_enable': True, 'bumper': True, 'running_mode': 'AUTO'}, 'active_task': False}}, 'blocked', 'bumper'),
            ('driver_error', {'preflight': {'state': {'is_enable': True, 'driver_error': True, 'running_mode': 'AUTO'}, 'active_task': False}}, 'blocked', 'driver_error'),
            ('charging', {'preflight': {'state': {'is_enable': True, 'is_charging': True, 'running_mode': 'AUTO'}, 'active_task': False}}, 'blocked', 'charging'),
            ('mapping', {'preflight': {'state': {'is_enable': True, 'is_mapping': True, 'running_mode': 'AUTO'}, 'active_task': False}}, 'blocked', 'mapping'),
            ('active_task', {'preflight': {'state': {'is_enable': True, 'running_mode': 'AUTO'}, 'active_task': True}}, 'blocked', 'active_task'),
            ('bridge_err', {'bridge_err': 'bridge_down'}, 'error', 'bridge_down'),
            ('release_rejected', {'prepare_result': {'success': False, 'error_code': 'native_navigation_release_rejected'}}, 'error', None),
            ('mux_unavailable', {'prepare_result': {'success': False, 'error_code': 'native_velocity_mux_unavailable'}}, 'error', None),
            ('delivery_uncertain', {'prepare_result': {'success': False, 'error_code': 'native_navigation_rpc_failed', 'delivery_uncertain': True}}, 'error', None),
            ('soft_stop_rejected', {'prepare_result': {'success': False, 'error_code': 'native_navigation_soft_stop_rejected'}}, 'error', None),
            ('stop_unconfirmed', {'prepare_result': {'success': False, 'error_code': 'native_navigation_stop_not_confirmed'}}, 'error', None),
            ('mode_err', {'mode_err': RuntimeError('mode_rejected')}, 'error', None),
            ('resume_err', {'resume_err': RuntimeError('resume_failed')}, 'error', None),
            ('unresolved', {'chassis_unresolved': True}, 'error', None),
            ('upper_dead', {'probe_state': {'ready': False}}, 'error', None),
            ('upper_fault', {'probe_state': {'ready': False, 'fault': True}}, 'error', None),
        ]
        for name, cfg, expected, token in cases:
            with self.subTest(case=name), tempfile.TemporaryDirectory() as tmp:
                permit, ctrl = Path(tmp) / 'p.json', Path(tmp) / 'c.json'
                b = Bundle()
                b.probe_state = cfg.get('probe_state', {'ready': True, 'mode': 1 if 'mode_err' in cfg else 3, 'paused': True})
                if 'mode_err' in cfg:
                    b.mode_err = cfg['mode_err']
                if 'resume_err' in cfg:
                    b.resume_err = cfg['resume_err']
                if cfg.get('chassis_unresolved'):
                    b.chassis_unresolved = True
                resumed = []
                b.on_resume = lambda: resumed.append(True)
                c = Client()
                if 'preflight' in cfg:
                    c.preflight_result = cfg['preflight']
                if 'preflight_err' in cfg:
                    c.preflight_err = cfg['preflight_err']
                if 'prepare_result' in cfg:
                    c.prepare_result = cfg['prepare_result']
                br = FakeBridge(err=cfg.get('bridge_err'))
                mod = BootRemote(b, c, br, permit_path=permit, controller_permit_path=ctrl,
                                 boot_id_fn=lambda: 'b1', controller_boot_id_fn=lambda: 'c1',
                                 retry_interval_s=0.01, window_s=0.04)
                res = [invalid URL]_once()
                self.assertEqual(res['state'], expected)
                self.assertFalse(permit.exists())
                if token:
                    self.assertIn(token, res.get('reason') or res.get('error', ''))
                if name != 'resume_err':
                    self.assertEqual(resumed, [])


class G12GuardTests(unittest.TestCase):
    def test_g12_bridge_guards_block_and_recover(self):
        for err in [
            'nonzero_remote_velocity:linear_x',
            'nonzero_remote_velocity:linear_y',
            'nonzero_remote_velocity:angular_z',
            'stale_remote_velocity',
            'missing_remote_velocity_publisher',
            'nonfinite_remote_velocity',
            'bridge_eof',
            'bridge_timeout',
        ]:
            with self.subTest(err=err), tempfile.TemporaryDirectory() as tmp:
                br = FakeBridge(err=err)
                mod = BootRemote(
                    Bundle(), Client(), br,
                    permit_path=Path(tmp) / 'p.json',
                    controller_permit_path=Path(tmp) / 'c.json',
                    boot_id_fn=lambda: 'b1', controller_boot_id_fn=lambda: 'c1',
                    retry_interval_s=0.01, window_s=0.05,
                )
                res = [invalid URL]_once()
                self.assertEqual(res['state'], 'error')
                self.assertIn(err, res['error'])
                br.err = None
                self.assertEqual(mod.recover()['state'], 'ready')


if __name__ == '__main__':
    unittest.main()

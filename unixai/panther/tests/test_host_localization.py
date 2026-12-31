"""Offline tests for host-managed static localization in controlled_spatial."""
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from controlled_spatial import ControlledSpatialPlugin, filter_body_returns


class HostLocalizationTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name)
        self.sock_path = root / 'control.sock'
        self.plugin = ControlledSpatialPlugin({
            'native_slam_pcd_dir': str(root / 'maps'),
            'native_slam_db_path': str(root / 'controlled_spatial.db'),
            'vendor_map_dir': str(root / 'native'),
            'localization_manager_socket': str(self.sock_path),
            'require_origin_localization': True,
        }, 'test', None)
        self.plugin.vendor_dir.mkdir()
        self.plugin.executor = Mock()
        self.plugin.node = SimpleNamespace(
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=100_000_000_000, to_msg=lambda: object())
            )
        )
        self.plugin.services = {'reset': Mock(service_is_ready=Mock(return_value=True))}
        self.plugin._call = Mock(return_value=SimpleNamespace(map_names=[], success=True))
        self.plugin.initial_pose_type = lambda: SimpleNamespace(
            header=SimpleNamespace(),
            pose=SimpleNamespace(
                pose=SimpleNamespace(position=SimpleNamespace(), orientation=SimpleNamespace()),
                covariance=[0.0] * 36,
            ),
        )
        self.plugin.initial_pose_pub = Mock()
        self.plugin.initial_pose_pub.get_subscription_count.return_value = 1

    def tearDown(self):
        self.plugin.node = None
        self.plugin.stop()
        self.plugin.store.conn.close()
        self.tmp.cleanup()

    def _create_archived_map(self, name, start_pose=None, yaml_text='image: map.pgm\nfree_thresh: 0.196\n'):
        map_dir = self.plugin.root / name
        map_dir.mkdir(parents=True, exist_ok=True)
        (map_dir / f'{name}.yaml').write_text(yaml_text, encoding='utf-8')
        self.plugin.store.save_map(name, map_dir, start_pose)
        return map_dir

    def _enable_host(self):
        self.plugin._host_managed = Mock(return_value=True)
        self.plugin._host_mode = Mock(return_value={'ok': True})

    def test_load_map_succeeds_without_calling_vendor_slam(self):
        p = self.plugin
        self._enable_host()
        start = {'x': 0.2, 'y': -0.1, 'yaw': 0.4}
        self._create_archived_map('room', start)
        p.scan_received = 10.0

        fake_now = 10.0
        ticks = 0

        def fake_sleep(_):
            nonlocal fake_now, ticks
            ticks += 1
            fake_now += 0.3
            if ticks == 1:
                p.grid = object()
            p.pose = dict(start)
            p.pose_source = 'tf:map->base_link'
            p.pose_received = fake_now
            p.scan_received = fake_now
            p.pose_stamp = 100.0 + fake_now - 10.0

        with (
            patch('controlled_spatial.time.monotonic', lambda: fake_now),
            patch('controlled_spatial.time.sleep', fake_sleep),
        ):
            result = p.dispatch('load_map', {'map_name': 'room'})

        self.assertEqual(result['state'], 'localized')
        self.assertEqual(result['map_name'], 'room')
        self.assertAlmostEqual(result['pose']['x'], start['x'])
        self.assertTrue(p.localization_verified)
        self.assertEqual(p.active_map, 'room')
        p._host_mode.assert_called_once_with('static', 'room')
        p._call.assert_not_called()

    def test_load_map_unknown_map_does_not_switch(self):
        p = self.plugin
        self._enable_host()
        p.active_map = 'existing'
        (p.root / 'no_yaml').mkdir()

        for map_name in ('missing', 'no_yaml'):
            result = p.dispatch('load_map', {'map_name': map_name})
            self.assertEqual(result['state'], 'error')
            self.assertIn('Unknown map', result['error'])

        self.assertEqual(p.active_map, 'existing')
        p._host_mode.assert_not_called()
        p._call.assert_not_called()

    def test_load_map_switch_failure_clears_active_map_and_blocks_navigation(self):
        p = self.plugin
        self._enable_host()
        p.active_map = 'previous'
        p.localization_verified = True
        p.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        p.pose_received = p.scan_received = time.monotonic()
        p.localized_after = 0.0
        self._create_archived_map('room', {'x': 0.0, 'y': 0.0, 'yaw': 0.0})
        p._host_mode.side_effect = RuntimeError('manager busy')
        p._navigate = Mock()

        result = p.dispatch('load_map', {'map_name': 'room'})
        self.assertEqual(result['state'], 'error')
        self.assertIn('manager busy', result['error'])
        self.assertIsNone(p.active_map)
        self.assertFalse(p.localization_verified)

        nav_result = p.dispatch('navigate_to_pose', {'x': 1.0, 'y': 0.0, 'yaw': 0.0})
        self.assertEqual(nav_result['state'], 'error')
        p._navigate.assert_not_called()

    def test_load_map_unsettled_localize_returns_localizing_and_blocks_navigation(self):
        p = self.plugin
        self._enable_host()
        start = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self._create_archived_map('room', start)
        p.scan_received = 10.0
        p._navigate = Mock()

        fake_now = 10.0

        def fake_sleep(_):
            nonlocal fake_now
            fake_now += 0.5
            p.grid = object()
            p.pose = {'x': 3.0, 'y': 3.0, 'yaw': 0.0}
            p.pose_source = 'tf:map->base_link'
            p.pose_received = fake_now
            p.scan_received = fake_now
            p.pose_stamp = 100.0 + fake_now - 10.0

        with (
            patch('controlled_spatial.time.monotonic', lambda: fake_now),
            patch('controlled_spatial.time.sleep', fake_sleep),
        ):
            result = p.dispatch('load_map', {'map_name': 'room'})
            self.assertEqual(result['state'], 'localizing')
            self.assertIn('did not settle', result['error'])
            self.assertGreaterEqual(fake_now, 18.0)
            self.assertFalse(p.localization_verified)
            nav_result = p.dispatch('navigate_to_pose', {'x': 1.0, 'y': 0.0, 'yaw': 0.0})

        self.assertEqual(nav_result['state'], 'error')
        self.assertIn('load_map', nav_result['error'])
        p._navigate.assert_not_called()

    def test_start_mapping_guards_do_not_switch_mode(self):
        p = self.plugin
        self._enable_host()
        p.scan_received = time.monotonic()

        # Duplicate via store, archived dir, and vendor_dir files
        p.store.save_map('in_store', p.root / 'in_store')
        (p.root / 'in_root').mkdir()
        (p.vendor_dir / 'in_vendor.posegraph').write_text('x', encoding='utf-8')
        for dup in ('in_store', 'in_root', 'in_vendor'):
            res = p.dispatch('start_mapping', {'map_name': dup})
            self.assertEqual(res['state'], 'error')
            self.assertIn('already exists', res['error'])

        # Missing scan
        p.scan_received = 0.0
        res = p.dispatch('start_mapping', {'map_name': 'fresh'})
        self.assertEqual(res['state'], 'error')
        self.assertIn('/scan', res['error'])

        # Active navigation
        p.scan_received = time.monotonic()
        p.nav = {'action_id': 'nav-1', 'state': 'navigating'}
        res = p.dispatch('start_mapping', {'map_name': 'fresh'})
        self.assertEqual(res['state'], 'error')
        self.assertIn('Stop navigation', res['error'])
        p.nav = None

        # Non-ASCII map name rejected under host manager
        res = p.dispatch('start_mapping', {'map_name': '三楼'})
        self.assertEqual(res['state'], 'error')
        self.assertIn('ASCII', res['error'])

        p._host_mode.assert_not_called()
        p._call.assert_not_called()

    def test_start_mapping_reset_failure_rolls_back_to_previous_map(self):
        p = self.plugin
        self._enable_host()
        p.active_map = 'room'
        p.scan_received = time.monotonic()
        p._call.side_effect = RuntimeError('reset boom')

        result = p.dispatch('start_mapping', {'map_name': 'new_map'})
        self.assertEqual(result['state'], 'error')
        self.assertIn('reset boom', result['error'])
        self.assertIsNone(p.active_map)
        self.assertFalse(p.mapping)
        self.assertEqual(p._host_mode.call_args_list, [call('mapping'), call('static', 'room')])

    def test_start_mapping_reset_failure_rolls_back_to_idle_without_previous_map(self):
        p = self.plugin
        self._enable_host()
        p.active_map = None
        p.scan_received = time.monotonic()
        p._call.side_effect = RuntimeError('slam crashed')

        result = p.dispatch('start_mapping', {'map_name': 'new_map'})
        self.assertEqual(result['state'], 'error')
        self.assertIn('slam crashed', result['error'])
        self.assertIsNone(p.active_map)
        self.assertEqual(p._host_mode.call_args_list, [call('mapping'), call('idle')])

    def test_start_mapping_switch_failure_rolls_back(self):
        p = self.plugin
        self._enable_host()
        p.scan_received = time.monotonic()

        p.active_map = 'room'
        p._host_mode.side_effect = [RuntimeError('mapping timeout'), {'ok': True}]
        res = p.dispatch('start_mapping', {'map_name': 'new_map'})
        self.assertEqual(res['state'], 'error')
        self.assertIn('mapping timeout', res['error'])
        self.assertFalse(p.mapping)
        self.assertIsNone(p.active_map)
        self.assertEqual(p._host_mode.call_args_list, [call('mapping'), call('static', 'room')])
        p._call.assert_not_called()

        p._host_mode.reset_mock()
        p.active_map = None
        p._host_mode.side_effect = [RuntimeError('mapping refused'), {'ok': True}]
        res2 = p.dispatch('start_mapping', {'map_name': 'new_map'})
        self.assertEqual(res2['state'], 'error')
        self.assertIn('mapping refused', res2['error'])
        self.assertFalse(p.mapping)
        self.assertIsNone(p.active_map)
        self.assertEqual(p._host_mode.call_args_list, [call('mapping'), call('idle')])
        p._call.assert_not_called()

    def test_start_mapping_rollback_failure_includes_both_errors(self):
        p = self.plugin
        self._enable_host()
        p.active_map = 'room'
        p.scan_received = time.monotonic()
        p._host_mode.side_effect = [{'ok': True}, RuntimeError('rollback timeout')]
        p._call.side_effect = RuntimeError('reset failed')

        result = p.dispatch('start_mapping', {'map_name': 'new_map'})
        self.assertEqual(result['state'], 'error')
        self.assertIn('reset failed', result['error'])
        self.assertIn('rollback timeout', result['error'])
        self.assertIsNone(p.active_map)

    def test_stop_mapping_archives_before_switch_and_handles_switch_failure(self):
        p = self.plugin
        self._enable_host()
        events = []

        def fake_call(name, **kwargs):
            events.append(('call', name))
            if name == 'save_map':
                (p.vendor_dir / 'room.yaml').write_text('image: room.pgm\nfree_thresh: 0.25\n', encoding='utf-8')
                (p.vendor_dir / 'room.pgm').write_bytes(b'P5')
            return SimpleNamespace(success=True)

        orig_archive = p._archive

        def tracked_archive(name):
            events.append(('archive', name))
            return orig_archive(name)

        def fake_host_mode(action, map_name=None):
            events.append(('host_mode', action, map_name))
            return {'ok': True}

        p._call = Mock(side_effect=fake_call)
        p._archive = tracked_archive
        p._host_mode = Mock(side_effect=fake_host_mode)
        p.mapping = True
        p.active_map = 'room'
        p.mapping_start_pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        p.pose = dict(p.mapping_start_pose)
        p.pose_received = time.monotonic()
        p.localized_after = 0.0
        p.grid = SimpleNamespace(
            data=[0],
            info=SimpleNamespace(
                width=1, height=1, resolution=0.05,
                origin=SimpleNamespace(
                    position=SimpleNamespace(x=0.0, y=0.0),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                ),
            ),
        )

        result = p.dispatch('stop_mapping', {})
        self.assertEqual(result['state'], 'saved')
        self.assertIn('load_map', result['message'])
        self.assertFalse(p.mapping)
        self.assertFalse(p.localization_verified)
        self.assertEqual(events, [('call', 'save_map'), ('archive', 'room'), ('host_mode', 'static', 'room')])

        # Missing archived yaml errors before switching
        p.mapping = True
        p.active_map = 'noyaml'
        p._host_mode.reset_mock()
        p._call = Mock(side_effect=lambda name, **kw:
                       (p.vendor_dir / 'noyaml.posegraph').write_text('x', encoding='utf-8'))
        res_missing = p.dispatch('stop_mapping', {})
        self.assertEqual(res_missing['state'], 'error')
        self.assertIn('noyaml.yaml', res_missing['error'])
        p._host_mode.assert_not_called()

        # Switch failure leaves mapping=False, active_map=None, and explains map was saved
        p.mapping = True
        p.active_map = 'room2'
        p._call = Mock(side_effect=lambda name, **kw:
                       (p.vendor_dir / 'room2.yaml').write_text('free_thresh: 0.196\n', encoding='utf-8'))
        p._host_mode.side_effect = RuntimeError('socket broken')
        res_fail = p.dispatch('stop_mapping', {})
        self.assertEqual(res_fail['state'], 'error')
        self.assertIn('saved', res_fail['error'])
        self.assertIn('load_map', res_fail['error'])
        self.assertFalse(p.mapping)
        self.assertIsNone(p.active_map)
        self.assertFalse(p.localization_verified)
        self.assertTrue(any(m['name'] == 'room2' for m in p.store.maps()))

    def test_archive_normalizes_free_thresh_only_on_archived_copy(self):
        p = self.plugin
        vendor_yaml = p.vendor_dir / 'room.yaml'
        vendor_yaml.write_text(
            'image: room.pgm\noccupied_thresh: 0.65\nfree_thresh: 0.25 # vendor\n',
            encoding='utf-8',
        )
        archived = p._archive('room')
        self.assertIn('free_thresh: 0.196 # vendor', (archived / 'room.yaml').read_text(encoding='utf-8'))
        self.assertIn('free_thresh: 0.25 # vendor', vendor_yaml.read_text(encoding='utf-8'))

        ok_yaml = p.vendor_dir / 'already_ok.yaml'
        ok_text = 'image: already_ok.pgm\nfree_thresh: 0.196\n'
        ok_yaml.write_text(ok_text, encoding='utf-8')
        archived_ok = p._archive('already_ok')
        self.assertEqual((archived_ok / 'already_ok.yaml').read_text(encoding='utf-8'), ok_text)

    def test_list_maps_host_managed(self):
        p = self.plugin
        self._enable_host()
        self._create_archived_map('beta')
        self._create_archived_map('alpha')
        (p.root / 'no_yaml').mkdir()
        (p.root / 'stray.yaml').write_text('x', encoding='utf-8')

        result = p.dispatch('list_maps', {})
        self.assertEqual(result['vendor_maps'], ['alpha', 'beta'])
        self.assertEqual({m['name'] for m in result['maps']}, {'alpha', 'beta'})
        p._call.assert_not_called()

    def test_unload_map_host_managed(self):
        p = self.plugin
        self._enable_host()
        p.active_map = 'room'
        p.localization_verified = True
        p.grid = object()
        p.pose = {'x': 1.0, 'y': 2.0, 'yaw': 0.0}

        result = p.dispatch('unload_map', {})
        self.assertEqual(result, {'state': 'idle', 'map_name': 'room'})
        self.assertIsNone(p.active_map)
        self.assertIsNone(p.grid)
        self.assertIsNone(p.pose)
        self.assertFalse(p.localization_verified)
        p._host_mode.assert_called_once_with('idle')
        p._call.assert_not_called()

    def test_unload_map_host_idle_failure_preserves_state(self):
        p = self.plugin
        self._enable_host()
        p.active_map = 'room'
        p.localization_verified = True
        p._host_mode.side_effect = RuntimeError('idle failed')

        result = p.dispatch('unload_map', {})
        self.assertEqual(result['state'], 'error')
        self.assertIn('idle failed', result['error'])
        self.assertEqual(p.active_map, 'room')
        self.assertTrue(p.localization_verified)
        p._call.assert_not_called()

    def test_without_host_service_uses_vendor_slam(self):
        p = self.plugin
        self.assertFalse(p._host_managed())
        p._call.return_value = SimpleNamespace(map_names=['vendor_room'], success=True)

        listed = p.dispatch('list_maps', {})
        self.assertEqual(listed['vendor_maps'], ['vendor_room'])
        self.assertEqual(p._call.call_args.args, ('get_map_list',))

        p.active_map = 'vendor_room'
        p._call.reset_mock()
        unloaded = p.dispatch('unload_map', {})
        self.assertEqual(unloaded, {'state': 'idle', 'map_name': 'vendor_room'})
        self.assertEqual([c.args for c in p._call.call_args_list], [('set_localization_mode',), ('reset',)])

    def test_host_mode_protocol_and_error_cases(self):
        p = self.plugin

        def make_socket(reply=None, connect_error=None):
            sock = MagicMock()
            sock.__enter__.return_value = sock
            if connect_error is not None:
                sock.connect.side_effect = connect_error
            if reply is not None:
                sock.makefile.return_value = io.BytesIO(reply)
            return sock

        ok_sock = make_socket(b'{"ok": true, "mode": "static"}\n')
        with patch('controlled_spatial.socket.AF_UNIX', 1, create=True):
            with patch('controlled_spatial.socket.socket', return_value=ok_sock):
                res = p._host_mode('static', 'room')
            self.assertEqual(res, {'ok': True, 'mode': 'static'})
            ok_sock.settimeout.assert_called_once_with(25)
            ok_sock.connect.assert_called_once_with(str(self.sock_path))
            sent = json.loads(ok_sock.sendall.call_args.args[0].decode('utf-8'))
            self.assertEqual(sent, {'action': 'static', 'map_name': 'room'})

            with patch('controlled_spatial.socket.socket', return_value=make_socket(b'')):
                with self.assertRaisesRegex(RuntimeError, 'empty response'):
                    p._host_mode('idle')

            err_sock = make_socket(b'{"ok": false, "error": "yaml missing"}\n')
            with patch('controlled_spatial.socket.socket', return_value=err_sock):
                with self.assertRaisesRegex(RuntimeError, 'yaml missing'):
                    p._host_mode('static', 'room')

            refused_sock = make_socket(connect_error=OSError('Connection refused'))
            with patch('controlled_spatial.socket.socket', return_value=refused_sock):
                with self.assertRaisesRegex(RuntimeError, 'Connection refused'):
                    p._host_mode('mapping')


    def test_bundled_self_filter_box_filters_chassis_and_keeps_external_points(self):
        import numpy as np
        import yaml

        cfg_path = Path(__file__).resolve().parents[1] / 'config.yaml'
        cfg = yaml.safe_load(cfg_path.read_text(encoding='utf-8'))
        box = cfg['plugins']['controlled_spatial']['self_filter_box_m']
        self.assertEqual(box, [-0.28, 0.28, -0.23, 0.23])
        for x, y, should_filter in (
            (0.273, -0.18, True),
            (-0.27, 0.22, True),
            (0.0, 0.30, False),
            (0.33, 0.0, False),
        ):
            scan = SimpleNamespace(
                header=object(), angle_min=math.atan2(y, x), angle_increment=0.0,
                range_min=0.05, range_max=10.0, ranges=[math.hypot(x, y)],
            )
            filtered, count = filter_body_returns(scan, np.eye(4), box)
            self.assertEqual(count, 1 if should_filter else 0, (x, y))
            self.assertEqual(math.isnan(filtered.ranges[0]), should_filter, (x, y))

    def test_bundled_max_bearing_drops_rays_grazing_the_rear_chassis(self):
        import numpy as np
        import yaml

        cfg_path = Path(__file__).resolve().parents[1] / 'config.yaml'
        cs = yaml.safe_load(cfg_path.read_text(encoding='utf-8'))['plugins']['controlled_spatial']
        base_from_laser = np.eye(4)
        base_from_laser[0, 3] = 0.22584
        scan = SimpleNamespace(
            header=object(), angle_min=math.radians(-131), angle_increment=math.radians(13),
            range_min=0.05, range_max=10.0, ranges=[0.50, 0.50],
        )
        filtered, count = filter_body_returns(
            scan, base_from_laser, cs['self_filter_box_m'], math.radians(cs['self_filter_max_bearing_deg']),
        )
        self.assertEqual(count, 1)
        self.assertTrue(math.isnan(filtered.ranges[0]))
        self.assertEqual(filtered.ranges[1], 0.50)


if __name__ == '__main__':
    unittest.main()

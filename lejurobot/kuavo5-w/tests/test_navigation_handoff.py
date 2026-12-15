import sys
import tempfile
import types
import unittest
from unittest.mock import patch

from host import navigation_rpc as rpc


def _make_rospy(messages=None, services=None):
    messages, services, calls = dict(messages or {}), dict(services or {}), []

    class ROSException(Exception):
        pass

    def wait_for_message(topic, msg_type, timeout=None):
        calls.append(('wait_for_message', topic))
        val = messages.get(topic)
        if callable(val):
            return val()
        if isinstance(val, list):
            if not val:
                raise ROSException(f'no message on {topic}')
            return val.pop(0)
        if isinstance(val, Exception):
            raise val
        if val is None:
            raise ROSException(f'no message on {topic}')
        return val

    def wait_for_service(name, timeout=None):
        calls.append(('wait_for_service', name))
        if name not in services:
            raise ROSException(f'no service {name}')

    def service_proxy(name, srv_type):
        def _call(**kw):
            calls.append(('service', name, kw))
            fn = services[name]
            return fn(**kw) if callable(fn) else fn
        return _call

    return types.SimpleNamespace(
        ROSException=ROSException, ERROR=4,
        init_node=lambda *a, **kw: calls.append(('init_node', a, kw)),
        wait_for_message=wait_for_message, wait_for_service=wait_for_service,
        ServiceProxy=service_proxy,
        Subscriber=lambda *a, **kw: types.SimpleNamespace(unregister=lambda: None),
        calls=calls,
    )


class DirectPointNavigationTests(unittest.TestCase):
    def _run(self, *, previous='/path_sequence_executor/dispatch_move_target', respawn='true',
             owners=None, shutdown_code=1, pids=(101, 202)):
        rospy = _make_rospy()
        direct = '/path_sequence_executor/dispatch_direct_move_target'
        params = {'/leju_node/service_move_to_target_driver': previous, '/run_id': 'run-1'}
        names = {'navigate': '/leju_node/move_to_target', 'check': '/leju_node/check_arrived', 'cancel': '/leju_node/set_dispatch_mode'}
        stypes = {k: types.SimpleNamespace(_type=f't/{k}', _md5sum=f'm/{k}') for k in names}
        owner_map = owners or {**{v: ['/leju_node'] for v in names.values()}, direct: ['/path_sequence_executor']}
        pid_iter = iter(pids)
        cur_pid = [next(pid_iter)]

        class Master:
            def __init__(self, caller): pass
            def getSystemState(self): return ([], [], list(owner_map.items()))
            def lookupService(self, n): return f'rosrpc://127.0.0.1:1/{n}'
            def lookupNode(self, n): return f'[invalid URL]'
            def getParam(self, k): return params[k]
            def setParam(self, k, v): params[k] = v
            def hasParam(self, k): return k in params

        class Proxy:
            def __init__(self, uri, transport=None): pass
            def __enter__(self): return self
            def __exit__(self, *a): pass
            def getPid(self, caller): return (1, '', cur_pid[0])
            def shutdown(self, caller, reason):
                if shutdown_code == 1:
                    cur_pid[0] = next(pid_iter, cur_pid[0])
                return (shutdown_code, '', 0)

        def get_headers(name, uri):
            if name == direct:
                return {'type': 'jaten_msgs/leju_MoveToTarget', 'md5sum': 'md5_direct'}
            for k, v in names.items():
                if v == name:
                    return {'type': stypes[k]._type, 'md5sum': stypes[k]._md5sum}
            return {}

        fake_jaten_srv = types.SimpleNamespace(leju_MoveToTarget=types.SimpleNamespace(_type='jaten_msgs/leju_MoveToTarget', _md5sum='md5_direct'))
        fake_nav = types.SimpleNamespace(Odometry=object)
        launch_xml = f'<launch><node name="leju_node" pkg="leju_mobile_base_msgs" type="leju_node" respawn="{respawn}"/></launch>'
        with tempfile.NamedTemporaryFile('w', suffix='.launch') as tf:
            tf.write(launch_xml)
            tf.flush()
            with patch.dict(sys.modules, {'rosgraph': types.SimpleNamespace(Master=Master),
                                          'rosservice': types.SimpleNamespace(get_service_headers=get_headers),
                                          'jaten_msgs': types.SimpleNamespace(srv=fake_jaten_srv),
                                          'jaten_msgs.srv': fake_jaten_srv,
                                          'nav_msgs': types.SimpleNamespace(msg=fake_nav), 'nav_msgs.msg': fake_nav}),                  patch('xmlrpc.client.ServerProxy', Proxy),                  patch('xml.etree.ElementTree.parse', lambda _p: __import__('xml.etree.ElementTree').etree.ElementTree.parse([invalid URL])),                  patch.object(rpc, 'confirm_software_stop'), patch.object(rpc, 'confirm_stationary'):
                rpc.ensure_point_navigation(rospy, names, stypes)
        return params

    def test_switches_to_direct_and_records_marker(self):
        params = self._run()
        self.assertEqual(params['/leju_node/service_move_to_target_driver'], '/path_sequence_executor/dispatch_direct_move_target')
        self.assertIn('/motus_kuavo/direct_navigation_binding', params)
        params2 = self._run(previous='/path_sequence_executor/dispatch_direct_move_target', pids=(101, 202))
        self.assertEqual(params2['/motus_kuavo/direct_navigation_binding']['pid'], 202)

    def test_rejection_matrix(self):
        direct_mismatch = {
            '/leju_node/move_to_target': ['/leju_node'], '/leju_node/check_arrived': ['/leju_node'],
            '/leju_node/set_dispatch_mode': ['/leju_node'], '/path_sequence_executor/dispatch_direct_move_target': ['/wrong'],
        }
        for name, kw, err in [
            ('unrecognized_binding', {'previous': '/other/service'}, 'native_navigation_unrecognized_point_binding'),
            ('non_respawning', {'respawn': 'false'}, 'native_navigation_wrapper_respawn_required'),
            ('shutdown_rejected', {'shutdown_code': 0}, 'native_navigation_wrapper_restart_rejected'),
            ('wrapper_mismatch', {'owners': {'/leju_node/move_to_target': ['/other']}}, 'native_navigation_wrapper_contract_mismatch'),
            ('direct_mismatch', {'owners': direct_mismatch}, 'native_navigation_direct_contract_mismatch'),
            ('invalid_pid', {'pids': (0,)}, 'native_navigation_wrapper_unavailable'),
        ]:
            with self.subTest(case=name), self.assertRaisesRegex(RuntimeError, err):
                self._run(**kw)
        with patch('time.sleep', lambda _s: None), patch('time.monotonic', side_effect=[0., 0., 10.]),              self.assertRaisesRegex(RuntimeError, 'native_navigation_wrapper_restart_unconfirmed'):
            self._run(pids=(101, 101))

    def test_tracker_process_identity_valid_and_invalid(self):
        class Master:
            def __init__(self, caller): pass
            def lookupNode(self, n): return '[https://www.google.com/search?q=http://127.0.0.1:99/](https://www.google.com/search?q=http://127.0.0.1:99/)'

        for pid, ok in [(42, True), (0, False), (-1, False)]:
            with self.subTest(pid=pid):
                class Proxy:
                    def __init__(self, uri, transport=None): pass
                    def __enter__(self): return self
                    def __exit__(self, *a): pass
                    def getPid(self, caller): return (1, '', pid)
                with patch.dict(sys.modules, {'rosgraph': types.SimpleNamespace(Master=Master)}),                      patch('xmlrpc.client.ServerProxy', Proxy):
                    if ok:
                        self.assertEqual(rpc.tracker_process_identity(), ('[https://www.google.com/search?q=http://127.0.0.1:99/](https://www.google.com/search?q=http://127.0.0.1:99/)', 42))
                    else:
                        with self.assertRaisesRegex(RuntimeError, 'native_navigation_tracker_unavailable'):
                            rpc.tracker_process_identity()


class ControlPreparationAndRpcTests(unittest.TestCase):
    def _chassis(self, *, enable=True, mapping=False, mode='AUTO', estop=False,
                 btn=False, bumper=False, err=False, charging=False):
        return types.SimpleNamespace(
            isEnable=enable, isMapping=mapping, runningMode=mode, softwareEstop=estop,
            estopButtonEvent=btn, bumperEvent=bumper, driverError=err, isCharging=charging,
        )

    def _run_main(self, op, *, chassis=None, track='IDLE', dispatch_ok=True):
        ch = chassis or self._chassis()
        tr = types.SimpleNamespace(status=track)
        rospy = _make_rospy(
            messages={'/jaten_behavior_node/robot_chassis_state': lambda: ch,
                      '/path_sequence_executor/path_track_state': lambda: tr},
            services={'/leju_node/set_dispatch_mode': lambda control_mode: types.SimpleNamespace(success=dispatch_ok),
                      '/leju_node/move_to_target': lambda **kw: types.SimpleNamespace(success=True, task_id='t1', __slots__=('success', 'task_id')),
                      '/leju_node/check_arrived': lambda **kw: types.SimpleNamespace(success=True, arrived=True, status=2, __slots__=('success', 'arrived', 'status'))},
        )
        fake_leju_srv = types.SimpleNamespace(MoveToTarget=object, CheckArrived=object, SetDispatchMode=object)
        fake_leju_msg = types.SimpleNamespace(MoveToTargetOptions=types.SimpleNamespace)
        fake_jaten_msg = types.SimpleNamespace(MotionState=object, RobotChassisState=object)
        fake_nav_msg = types.SimpleNamespace(Odometry=object)
        mods = {
            'rospy': rospy, 'rosgraph': types.SimpleNamespace(), 'rosservice': types.SimpleNamespace(),
            'leju_mobile_base_msgs': types.SimpleNamespace(srv=fake_leju_srv, msg=fake_leju_msg),
            'leju_mobile_base_msgs.srv': fake_leju_srv, 'leju_mobile_base_msgs.msg': fake_leju_msg,
            'jaten_msgs': types.SimpleNamespace(msg=fake_jaten_msg), 'jaten_msgs.msg': fake_jaten_msg,
            'nav_msgs': types.SimpleNamespace(msg=fake_nav_msg), 'nav_msgs.msg': fake_nav_msg,
        }
        req = {'operation': op, 'master': '[https://www.google.com/search?q=http://127.0.0.1:11311](https://www.google.com/search?q=http://127.0.0.1:11311)', 'ros_ip': '127.0.0.1', 'args': {}}
        with patch.dict(sys.modules, mods),              patch.object(rpc, 'read_stop_epoch', return_value=1), patch.object(rpc, 'verify_velocity_mux'),              patch.object(rpc, 'select_navigation_source'), patch.object(rpc, 'select_remote_source'),              patch.object(rpc, 'select_upper_source'), patch.object(rpc, 'confirm_software_stop'),              patch.object(rpc, 'confirm_stationary'), patch.object(rpc, 'cancel_tracker_held'),              patch.object(rpc, 'guarded_navigation_release', side_effect=lambda ep, fn: fn()):
            return rpc.main(req), rospy

    def test_hot_and_cold_handoff_modes(self):
        for op in ('prepare', 'remote_ready', 'upper_handoff'):
            for mode in ('MANUAL', 'AUTO'):
                with self.subTest(op=op, mode=mode):
                    res, _ = self._run_main(op, chassis=self._chassis(mode=mode, estop=False))
                    self.assertTrue(res['success'] and res['hot_handoff'])
                    self.assertFalse(res['software_estop'])
            with self.subTest(op=op, recovery='estop'):
                res, _ = self._run_main(op, chassis=self._chassis(mode='AUTO', estop=True))
                self.assertTrue(res['success'])
                self.assertFalse(res['software_estop'])
                self.assertNotIn('hot_handoff', res)

    def test_soft_stop_manual_hold_preflight_and_rejections(self):
        self.assertTrue(self._run_main('soft_stop')[0]['software_estop'])
        self.assertFalse(self._run_main('manual_hold')[0]['software_estop'])
        res, _ = self._run_main('remote_preflight', track='TRACKING')
        self.assertTrue(res['active_task'] and res['state']['is_enable'])
        with self.assertRaisesRegex(RuntimeError, 'native_navigation_soft_stop_rejected'):
            self._run_main('soft_stop', dispatch_ok=False)
        with self.assertRaisesRegex(RuntimeError, 'native_navigation_hold_rejected'):
            self._run_main('manual_hold', dispatch_ok=False)

    def test_velocity_source_selectors_and_guard(self):
        rospy = _make_rospy()
        for fn in ([invalid URL]_navigation_source, [invalid URL]_remote_source, [invalid URL]_upper_source):
            with self.subTest(fn=fn.__name__), patch.object(rpc, 'select_velocity_source', return_value=True) as m:
                fn(rospy)
                m.assert_called_once()
        guarded = []
        with patch.object(rpc, 'select_velocity_source', side_effect=lambda *a, guard=None, **kw: guard() if guard else None):
            [invalid URL]_navigation_source(rospy, guard=lambda: guarded.append(True))
        self.assertEqual(guarded, [True])

    def test_stop_epoch_error_codes_and_camera_enable(self):
        with patch.object(rpc, 'read_stop_epoch', return_value=5):
            self.assertEqual(rpc.guarded_navigation_release(5, lambda: 'ok'), 'ok')
            with self.assertRaisesRegex(RuntimeError, 'native_navigation_superseded_by_stop'):
                rpc.guarded_navigation_release(4, lambda: 'ok')

        for exc, expected in [
            (RuntimeError('native_navigation_release_rejected'), 'native_navigation_release_rejected'),
            (RuntimeError('chassis_manual_state_changed'), 'chassis_manual_state_changed'),
            (RuntimeError('boot_remote_failed'), 'boot_remote_failed'),
            (RuntimeError('unexpected error!'), 'native_navigation_rpc_failed'),
            (ValueError('native_bad'), 'native_navigation_rpc_failed'),
        ]:
            self.assertEqual(rpc.rpc_error_code(exc), expected)

        for card in ('camera_left', 'camera_right'):
            with self.subTest(card=card):
                rospy = _make_rospy(services={f'/{card}/set_camera_enabled': lambda [invalid URL] types.SimpleNamespace(success=data)})
                fake_std = types.SimpleNamespace(SetBool=object)
                with patch.dict(sys.modules, {'rospy': rospy, 'std_srvs': types.SimpleNamespace(srv=fake_std), 'std_srvs.srv': fake_std}):
                    res = rpc.main({'operation': 'camera_enable', 'master': '[https://www.google.com/search?q=http://127.0.0.1:11311](https://www.google.com/search?q=http://127.0.0.1:11311)',
                                    'ros_ip': '127.0.0.1', 'args': {'card': card}})
                self.assertTrue(res['success'])
        with self.assertRaisesRegex(ValueError, 'invalid_chassis_camera'):
            rpc.main({'operation': 'camera_enable', 'master': '[https://www.google.com/search?q=http://127.0.0.1:11311](https://www.google.com/search?q=http://127.0.0.1:11311)',
                      'ros_ip': '127.0.0.1', 'args': {'card': 'camera_head'}})


if __name__ == '__main__':
    unittest.main()

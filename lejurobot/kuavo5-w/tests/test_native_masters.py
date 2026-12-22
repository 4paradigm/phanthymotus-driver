"""Chassis RPC routing stays separate from read-only upper control feedback."""
import importlib.util
from pathlib import Path
import sys
import threading
import types
import unittest
from unittest.mock import patch

import test_controlled_spatial
from spatial_client import JatenClient
from upper_velocity_bridge import BridgeStream

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('native_master_rpc', ROOT/'host/navigation_rpc.py')
rpc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rpc)


class NativeMasterTests(unittest.TestCase):
    def client(self, chassis_master=None):
        self.calls = []
        target = {'address': '192.168.26.22', 'ros_ip': '192.168.26.22'}
        if chassis_master:
            target['master'] = chassis_master
        def run(role, target, request, source, secrets, **kwargs):
            self.calls.append(request)
            return {'ok': True, 'result': {'owner': '/leju_node'}}
        def stream(role, target, request, source, secrets):
            self.calls.append(request)
            return types.SimpleNamespace(stdin=types.SimpleNamespace(fileno=lambda: 123))
        manager = types.SimpleNamespace(settings={'master': 'http://upper:11311'},
            state_dir=Path('/unused'), _target=lambda role: target,
            transport=types.SimpleNamespace(run=run, open_stream=stream, open_module=stream))
        return JatenClient(manager)

    def test_native_services_default_to_chassis_and_keep_upper_guard_address(self):
        client = self.client()
        with patch('spatial_client.load_secrets', return_value={}):
            client.native('probe')
        self.assertEqual(self.calls[0]['master'], 'http://127.0.0.1:11311')
        self.assertEqual(self.calls[0]['upper_master'], 'http://upper:11311')

    def test_explicit_chassis_master_override_is_honored(self):
        client = self.client('http://chassis-site:11411')
        with patch('spatial_client.load_secrets', return_value={}):
            client.native('probe')
        self.assertEqual(self.calls[0]['master'], 'http://chassis-site:11411')
        self.assertEqual(self.calls[0]['upper_master'], 'http://upper:11311')

    def test_keyboard_guard_uses_the_same_chassis_master(self):
        client = self.client()
        with patch('upper_velocity_bridge.load_secrets', return_value={}), \
                patch('upper_velocity_bridge.os.set_blocking'):
            BridgeStream(client)
        self.assertEqual(self.calls[0]['master'], 'http://127.0.0.1:11311')

    def test_rpc_keeps_fixed_failure_codes_and_redacts_arbitrary_peer_text(self):
        self.assertEqual(rpc.rpc_error_code(RuntimeError('native_navigation_services_need_one_common_owner')),
                         'native_navigation_services_need_one_common_owner')
        for message in ('https://user:secret@peer/path', 'secret_value', 'remote error with credentials'):
            self.assertEqual(rpc.rpc_error_code(RuntimeError(message)), 'native_navigation_rpc_failed')


class UpperObservationTests(unittest.TestCase):
    def test_navigation_rpc_has_no_raw_tcpros_socket_code(self):
        source = (Path(__file__).resolve().parents[1] / 'host/navigation_rpc.py').read_text()
        self.assertNotIn('TCPROSTransport', source)
        self.assertNotIn('TCPROSSub', source)
        self.assertTrue(callable(rpc.UpperMasterObserver))
        self.assertTrue(callable(rpc._upper_master_rospy_worker))

    def test_worker_verifies_publisher_and_forwards_rospy_callbacks(self):
        import queue
        out = queue.Queue()
        stop = threading.Event()
        callbacks = {}
        unregistered = []
        fake_rospy = types.SimpleNamespace(
            FATAL=16,
            init_node=lambda *a, **kw: None,
            get_name=lambda: '/kuavo5w_upper_idle_observer',
            is_shutdown=lambda: stop.is_set(),
            Subscriber=lambda topic, kind, cb, **kw: (
                callbacks.__setitem__(topic, cb)
                or types.SimpleNamespace(unregister=lambda: unregistered.append(topic))
            ),
        )
        fake_rosgraph = types.SimpleNamespace(
            Master=lambda name: types.SimpleNamespace(
                getSystemState=lambda: ([('/joy', ['/sdk']), ('/move_base/base_cmd_vel', ['/nodelet_manager'])], [], [])
            )
        )
        mods = {
            'rospy': fake_rospy, 'rosgraph': fake_rosgraph,
            'geometry_msgs.msg': types.SimpleNamespace(Twist=object),
            'sensor_msgs.msg': types.SimpleNamespace(Joy=object),
            'std_msgs.msg': types.SimpleNamespace(Bool=object),
        }
        with patch.dict(sys.modules, mods):
            t = threading.Thread(
                target=rpc._upper_master_rospy_worker,
                args=('http://upper:11311', None, [('joy', '/joy', '/sdk')], out, stop),
                daemon=True,
            )
            t.start()
            self.assertEqual(out.get(timeout=2), ('ready', True))
            callbacks['/joy'](types.SimpleNamespace(
                axes=[0.] * 8, buttons=[0] * 11,
                _connection_header={'callerid': '/sdk', 'latching': '0'},
            ))
            self.assertEqual(out.get(timeout=2), ('joy', True))
            stop.set()
            t.join(2)
        self.assertEqual(unregistered, ['/joy'])

    def test_worker_rejects_unverified_publisher(self):
        import queue
        out = queue.Queue()
        stop = threading.Event()
        fake_rospy = types.SimpleNamespace(
            FATAL=16, init_node=lambda *a, **kw: None,
            get_name=lambda: '/kuavo5w_upper_idle_observer', is_shutdown=lambda: True,
        )
        fake_rosgraph = types.SimpleNamespace(
            Master=lambda name: types.SimpleNamespace(
                getSystemState=lambda: ([('/joy', ['/other'])], [], [])
            )
        )
        mods = {
            'rospy': fake_rospy, 'rosgraph': fake_rosgraph,
            'geometry_msgs.msg': types.SimpleNamespace(Twist=object),
            'sensor_msgs.msg': types.SimpleNamespace(Joy=object),
            'std_msgs.msg': types.SimpleNamespace(Bool=object),
        }
        with patch.dict(sys.modules, mods):
            rpc._upper_master_rospy_worker('http://upper:11311', None, [('joy', '/joy', '/sdk')], out, stop)
        self.assertEqual(out.get(timeout=1), ('error', 'boot_remote_upper_publisher_unconfirmed'))


if __name__ == '__main__':
    unittest.main()

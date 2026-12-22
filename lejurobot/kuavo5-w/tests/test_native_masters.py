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
    def test_navigation_rpc_is_chassis_local_without_raw_tcpros_or_cross_master_observer(self):
        source = (Path(__file__).resolve().parents[1] / 'host/navigation_rpc.py').read_text()
        self.assertNotIn('TCPROSTransport', source)
        self.assertNotIn('TCPROSSub', source)
        self.assertNotIn('UpperTopicObservation', source)
        self.assertNotIn('remote_idle_guard', source)
        self.assertTrue(callable(rpc.try_idle_handoff))


if __name__ == '__main__':
    unittest.main()

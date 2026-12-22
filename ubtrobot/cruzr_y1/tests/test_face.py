"""Head expression screen card contracts against fake firmware; never touches the screen."""
import base64
import json
import unittest
from pathlib import Path
from unittest.mock import Mock

from face import BUILTIN, FacePlugin, RESERVED
from native_backend import NativeBackend

SERVICE = 'rosanext.expression.grpc.Expresser'


def worker(safety=None):
    result = Mock()
    calls = []

    def call(method, **params):
        calls.append((method, params))
        if method == 'face.status':
            return {'expressing': 'idle'}
        if method == 'estop.latest':
            if isinstance(safety, Exception):
                raise safety
            return {'estop': None, 'fault': None} if safety is None else safety
        return {'accepted': True}
    result.call.side_effect = call
    result.calls = calls
    return result


class FaceCardTests(unittest.TestCase):
    def test_show_rejects_names_outside_the_allowed_list_before_any_io(self):
        for expression in ('boot', 'e_stop', 'fault', 'low_battery', 'zz_unknown', 'task_normal.mp4', '', None, 3, ['default']):
            with self.subTest(expression=expression):
                remote = worker()
                result = FacePlugin({}, remote).dispatch('show', {'expression': expression})
                self.assertEqual('error', result['state'])
                self.assertEqual('expression_not_allowed', result['error'])
                remote.call.assert_not_called()

    def test_builtin_and_custom_names_pass_through_with_the_bare_name(self):
        for expression in BUILTIN + ('zz_demo',):
            with self.subTest(expression=expression):
                remote = worker()
                result = FacePlugin({'custom': ['zz_demo']}, remote).dispatch('show', {'expression': expression})
                self.assertEqual(('completed', expression), (result['state'], result['expression']))
                self.assertEqual([('estop.latest',), ('face.express',)], [(method,) for method, _ in remote.calls])
                self.assertEqual({'expression': expression}, remote.calls[1][1])

    def test_show_refuses_while_an_estop_or_fault_screen_may_be_showing(self):
        for safety in ({'estop': True, 'fault': False}, {'estop': False, 'fault': True}):
            with self.subTest(safety=safety):
                remote = worker(safety)
                result = FacePlugin({}, remote).dispatch('show', {'expression': 'task_normal'})
                self.assertEqual(('error', 'face_safety_expression_active'), (result['state'], result['error']))
                self.assertEqual(['estop.latest'], [method for method, _ in remote.calls])
        remote = worker(TimeoutError('safety status unavailable'))
        result = FacePlugin({}, remote).dispatch('show', {'expression': 'task_normal'})
        self.assertEqual('error', result['state'])
        self.assertEqual(['estop.latest'], [method for method, _ in remote.calls])
        remote = worker({'estop': None, 'fault': None, 'available': False})
        self.assertEqual('completed', FacePlugin({}, remote).dispatch('show', {'expression': 'default'})['state'])

    def test_start_and_info_report_the_vendor_status_and_the_allowed_names(self):
        remote = worker()
        card = FacePlugin({'custom': ['zz_demo']}, remote)
        self.assertEqual(('ready', 'idle'), (card.dispatch('start', {})['state'], card.dispatch('start', {})['expressing']))
        info = card.dispatch('info', {})
        self.assertEqual(('idle', 'idle'), (info['state'], info['expressing']))
        self.assertEqual(list(BUILTIN + ('zz_demo',)), info['allowed'])
        self.assertEqual(list(RESERVED), info['reserved'])
        self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
        self.assertEqual('error', card.dispatch('wave', {})['state'])
        remote.call.side_effect = TimeoutError('screen unreachable')
        self.assertIn('screen unreachable', FacePlugin({}, remote).dispatch('info', {})['error'])

    def test_custom_names_are_validated_when_the_card_is_built(self):
        card = FacePlugin({'custom': ['zz_demo', 'hello_2']}, worker())
        self.assertEqual(BUILTIN + ('zz_demo', 'hello_2'), card.allowed)
        self.assertEqual(list(card.allowed), card.get_tool()['inputSchema']['properties']['expression']['enum'])
        self.assertEqual('face', card.get_tool()['inputSchema']['x-resource'])
        self.assertNotIn('confirm_motion', card.get_tool()['inputSchema']['properties'])
        for custom in ('zz_demo', ['e_stop'], ['boot'], ['task_normal'], ['a-b'], ['Demo'], ['x.mp4'], [''], ['a', 'a'], [1], ['x' * 33]):
            with self.subTest(custom=custom), self.assertRaisesRegex(ValueError, 'face_custom_names_invalid'):
                FacePlugin({'custom': custom}, worker())


class FaceBackendTests(unittest.TestCase):
    def backend(self):
        rpc = Mock()

        def call(board, service, method, args=None, timeout=3):
            if method == 'GetStatus':
                return {'value': {'expressing': 'idle'}} if args == {'device_id': 'expresser_face'} else {}
            return {}
        rpc.call.side_effect = call
        return NativeBackend(Mock(), rpc, Mock()), rpc

    def test_face_calls_use_the_motion_board_expresser_with_its_device_id(self):
        backend, rpc = self.backend()
        self.assertEqual({'expressing': 'idle'}, backend.call('face.status', {}))
        self.assertEqual({'accepted': True}, backend.call('face.express', {'expression': 'task_normal'}))
        self.assertEqual([('motion', SERVICE, 'GetStatus', {'device_id': 'expresser_face'}),
                          ('motion', SERVICE, 'Express', {'device_id': 'expresser_face', 'what': 'task_normal'})],
                         [(c.args[0], c.args[1], c.args[2], c.args[3]) for c in rpc.call.call_args_list])
        with self.assertRaises(RuntimeError):
            backend.call('face.reset', {})

    def test_expresser_descriptor_ships_in_the_protocol_file(self):
        from google.protobuf import descriptor_pb2, descriptor_pool
        path = Path(__file__).resolve().parent.parent / 'protocol' / 'firmware-0.10.json'
        record = json.loads(path.read_text())['rosanext/expression/grpc/expression.proto']
        pool = descriptor_pool.DescriptorPool()
        pool.Add(descriptor_pb2.FileDescriptorProto.FromString(base64.b64decode(record)))
        service = pool.FindServiceByName(SERVICE)
        self.assertEqual({'Express', 'GetStatus', 'SubscribeStatus'}, set(service.methods_by_name))
        request = service.methods_by_name['Express'].input_type
        self.assertEqual({'device_id', 'what'}, {field.name for field in request.fields})


if __name__ == '__main__':
    unittest.main()

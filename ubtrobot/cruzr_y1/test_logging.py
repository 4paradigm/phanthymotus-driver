"""Worker logging regressions run in an isolated process without the ROSA SDK."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


class WorkerLoggingTests(unittest.TestCase):
    def test_deployed_bundle_installs_writer_before_helpers_and_sanitizes_access(self):
        root = Path(__file__).resolve().parents[2]
        source = Path(__file__).parent / 'deploy/worker'
        with tempfile.TemporaryDirectory() as folder:
            bundle = Path(folder)
            shutil.copy(source / 'main.py', bundle / 'main.py')
            (bundle / 'common').mkdir()
            shutil.copy(root / 'common/logsafe.py', bundle / 'common/logsafe.py')
            # This import executes before main's ordinary imports, proving startup ordering.
            (bundle / 'behavior.py').write_text(
                'import sys\n'
                'from common import logsafe\n'
                'assert isinstance(sys.stdout, logsafe.LineAtomicStream)\n'
                'assert isinstance(sys.stderr, logsafe.LineAtomicStream)\n'
                'print("helper-loaded")\n'
                'BehaviorBridge = current = None\n')
            script = r'''
import main
import sys
import threading
from common import logsafe
handler = main.make_handler(None, None).__new__(main.make_handler(None, None))
handler.client_address = ('127.0.0.1', 1)
handler.log_message('request %s', '\x00')
handler.log_message('request %s', chr(0) + chr(27) + '\n' + '中' + 'x' * 1000)
threads = [threading.Thread(target=lambda i=i: print('record-' + str(i) + ':' + 'x' * 10000)) for i in range(8)]
for thread in threads: thread.start()
for thread in threads: thread.join()
print('stderr-' + chr(0) + 'ok', file=sys.stderr)
print('limit=' + str(logsafe.PIPE_BUF))
'''
            env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
            result = subprocess.run([sys.executable, '-c', script], cwd=bundle,
                                    env=env, capture_output=True, text=True)
            self.assertEqual(0, result.returncode, result.stderr)
            lines = result.stdout.splitlines()
            self.assertEqual('helper-loaded', lines[0])
            access = [line for line in lines if line.startswith('[worker-http]')]
            self.assertEqual(2, len(access))
            self.assertIn(r'\x00\x1b', access[1])
            self.assertIn(r'\u4e2d', access[1])
            self.assertLessEqual(len(access[1]), len('[worker-http] 127.0.0.1 ') + 200)
            limit = int(lines[-1].split('=')[1])
            records = [line for line in lines if line.startswith('record-')]
            self.assertEqual(8, len(records))
            for index in range(8):
                self.assertEqual(1, sum(line.startswith(f'record-{index}:') for line in records))
            for line in lines:
                self.assertLessEqual(len(line.encode()) + 1, limit)
                self.assertNotIn('\x00', line)
                self.assertNotIn('\x1b', line)
            self.assertEqual('stderr-ok\n', result.stderr)

    def test_hot_rpc_sampling_keeps_errors_and_recovery(self):
        from unittest.mock import patch
        from test_worker import worker_module
        handler_type = worker_module.make_handler(None, None)

        def request(method, failed=False, status=200):
            handler = handler_type.__new__(handler_type)
            handler.client_address = ('127.0.0.1', 1)
            handler.requestline = 'POST /rpc HTTP/1.1'
            handler._rpc_method = method
            handler._rpc_failed = failed
            handler.log_request(status)

        with patch('builtins.print') as output:
            for _ in range(250):
                request('camera.capture_frame')
            self.assertEqual(3, output.call_count)
            for count, call in zip((1, 100, 200), output.call_args_list):
                self.assertIn(f'sample={count}', call.args[0])
            request('camera.capture_frame', failed=True)
            request('camera.capture_frame', failed=True)
            self.assertEqual(5, output.call_count)
            self.assertIn('outcome=error', output.call_args.args[0])
            request('camera.capture_frame')
            self.assertEqual(6, output.call_count)
            self.assertIn('sample=1', output.call_args.args[0])
            request('camera.capture_frame')
            self.assertEqual(6, output.call_count)
            # Each method has its own counter; uncommon operations stay audited.
            request('chassis.drive')
            request('skills.start')
            request('skills.start')
            request('camera.capture_frame', status=404)
            self.assertEqual(10, output.call_count)

    def test_rpc_error_envelope_is_logged_even_with_http_200(self):
        from io import BytesIO
        from unittest.mock import patch
        from test_worker import worker_module
        handler_type = worker_module.make_handler(None, None)
        handler = handler_type.__new__(handler_type)
        handler.client_address = ('127.0.0.1', 1)
        handler.requestline = 'POST /rpc HTTP/1.1'
        handler._rpc_method = 'camera.capture_frame'
        handler.wfile = BytesIO()
        handler.send_response = lambda status: handler.log_request(status)
        handler.send_header = lambda *args: None
        handler.end_headers = lambda: None
        with patch('builtins.print') as output:
            for _ in range(3):
                handler._send(200, {'id': 1, 'error': {'code': 'TimeoutError'}})
            self.assertEqual(3, output.call_count)
            self.assertTrue(all('outcome=error' in call.args[0] for call in output.call_args_list))

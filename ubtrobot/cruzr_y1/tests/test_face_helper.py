"""The motion-board file helper against a simulated screen; no hardware, no adb."""
import contextlib
import hashlib
import importlib.util
import io
import json
import os
import socket
import subprocess
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest.mock import patch

SOURCE = Path(__file__).resolve().parent.parent / 'face_helper' / 'face_file_helper.py'
TOKEN = 'f1' * 32


def load_helper():
    spec = importlib.util.spec_from_file_location('face_file_helper', SOURCE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeScreen:
    """Stands in for adb and for the screen's /oem/resource directory."""

    def __init__(self, builtins, corrupt=False):
        self.files = {name + '.mp4': hashlib.sha256(name.encode()).hexdigest() for name in builtins}
        self.pushes = []
        self.corrupt = corrupt
        self.offline = False    # every shell command fails
        self.stubborn = False   # rm has no effect

    @staticmethod
    def result(code, text):
        return subprocess.CompletedProcess((), code, text.encode(), b'')

    def adb(self, *args, timeout=30):
        command = args[0]
        if command == 'shell' and self.offline:
            return self.result(1, '')
        if command == 'shell' and args[1].startswith('ls '):
            return self.result(0, '\n'.join(sorted(self.files)))
        if command == 'shell' and args[1].startswith('sha256sum '):
            digest = self.files.get(args[1].split()[-1].rsplit('/', 1)[1])
            return self.result(0 if digest else 1, (digest or '') + '  screen')
        if command == 'shell' and args[1].startswith('rm -f '):
            if not self.stubborn:
                self.files.pop(args[1].split()[-1].rsplit('/', 1)[1], None)
            return self.result(0, '')
        if command == 'push':
            self.pushes.append(args[2])
            with open(args[1], 'rb') as handle:
                data = handle.read()
            if self.corrupt:
                data = data[:-1]
            self.files[args[2].rsplit('/', 1)[1]] = hashlib.sha256(data).hexdigest()
            return self.result(0, '')
        raise AssertionError(args)


class HelperCase(unittest.TestCase):
    def setUp(self):
        self.helper = load_helper()
        self.log = self.helper.Handler.log_message
        self.folder = tempfile.TemporaryDirectory()
        self.screen = FakeScreen(self.helper.BUILTIN)
        with open(os.path.join(self.folder.name, 'token'), 'w') as handle:
            handle.write(TOKEN + '\n')
        patches = [patch.object(self.helper, 'STATE_DIR', self.folder.name),
                   patch.object(self.helper, 'TOKEN_FILE', os.path.join(self.folder.name, 'token')),
                   patch.object(self.helper, 'INSTALLED_FILE', os.path.join(self.folder.name, 'installed.json')),
                   patch.object(self.helper, 'adb', self.screen.adb),
                   patch.object(self.helper.Handler, 'timeout', 1),
                   patch.object(self.helper.Handler, 'log_message', lambda *args: None)]
        for item in patches:
            item.start()
            self.addCleanup(item.stop)
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), self.helper.Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)
        self.addCleanup(self.folder.cleanup)
        self.url = 'http://127.0.0.1:%d/face/files' % self.server.server_address[1]

    def call(self, method, name='', body=b'', token=TOKEN):
        request = urllib.request.Request(self.url + ('/' + name if name else ''), data=body, method=method)
        if token:
            request.add_header('Authorization', 'Bearer ' + token)
        try:
            with urllib.request.urlopen(request, timeout=10) as response:
                return response.status, json.loads(response.read())
        except urllib.error.HTTPError as error:
            return error.code, json.loads(error.read())

    def installed(self):
        return self.helper.installed()

    def raw_put(self, declared, sent=b''):
        """One PUT over a bare socket, with a Content-Length of the test's choosing."""
        with socket.create_connection(self.server.server_address, timeout=10) as client:
            head = ('PUT /face/files/zz_demo HTTP/1.1\r\nHost: localhost\r\n'
                    'Authorization: Bearer %s\r\nContent-Length: %d\r\n\r\n' % (TOKEN, declared)).encode()
            client.sendall(head + sent)
            return client.recv(4096)


class HelperTests(HelperCase):
    def test_an_upload_is_pushed_to_the_screen_verified_and_recorded(self):
        status, payload = self.call('PUT', 'zz_demo', b'mp4-bytes')
        self.assertEqual((200, True, 'zz_demo'), (status, payload['ok'], payload['name']))
        self.assertEqual((hashlib.sha256(b'mp4-bytes').hexdigest(), 9), (payload['sha256'], payload['bytes']))
        self.assertEqual(hashlib.sha256(b'mp4-bytes').hexdigest(), self.screen.files['zz_demo.mp4'])
        self.assertEqual(['zz_demo'], self.installed())
        self.assertEqual(['/oem/resource/zz_demo.mp4'], self.screen.pushes)
        self.assertEqual([], [name for name in os.listdir(self.folder.name) if name.startswith('.incoming')])

    def test_the_listing_names_the_files_on_the_screen_and_what_the_helper_installed(self):
        self.call('PUT', 'zz_demo', b'mp4-bytes')
        status, payload = self.call('GET', token=TOKEN + 'wrong')
        self.assertEqual((401, 'unauthorized'), (status, payload['error']))
        status, payload = self.call('GET')
        self.assertEqual(200, status)
        self.assertEqual(sorted(self.helper.BUILTIN) + ['zz_demo'], payload['files'])
        self.assertEqual(['zz_demo'], payload['installed'])

    def test_requests_without_the_token_are_refused_before_anything_is_touched(self):
        for method, name in (('PUT', 'zz_demo'), ('DELETE', 'default'), ('GET', '')):
            for token in ('', 'Bearer ' + TOKEN, TOKEN + '0'):
                with self.subTest(method=method, token=token):
                    status, payload = self.call(method, name, b'mp4-bytes', token=token)
                    self.assertEqual((401, 'unauthorized'), (status, payload['error']))
        self.assertEqual([], self.screen.pushes)
        self.assertEqual([], self.installed())
        self.assertNotIn('zz_demo.mp4', self.screen.files)

    def test_names_outside_the_rule_and_empty_or_large_bodies_are_refused(self):
        for name in ('Bad-Name', 'a' * 33, 'a.mp4', 'a/b'):
            with self.subTest(name=name):
                status, payload = self.call('PUT', name, b'mp4-bytes')
                self.assertEqual((400, 'invalid_name'), (status, payload['error']))
        status, payload = self.call('PUT', 'zz_demo', b'')
        self.assertEqual((413, 'invalid_size'), (status, payload['error']))
        # Refused on the declared length alone, before the body is read.
        self.assertIn(b'413', self.raw_put(2 * 1024 * 1024 + 1))
        self.assertEqual([], self.screen.pushes)

    def test_the_vendor_animations_cannot_be_overwritten_or_deleted(self):
        status, payload = self.call('PUT', 'e_stop', b'mp4-bytes')
        self.assertEqual((409, 'reserved_name'), (status, payload['error']))
        for name in ('default', 'boot', 'zz_never_uploaded'):
            with self.subTest(name=name):
                status, payload = self.call('DELETE', name)
                self.assertEqual((409, 'not_installed_by_helper'), (status, payload['error']))
        self.assertEqual(17, len(self.screen.files))
        self.assertNotIn('e_stop.mp4', self.screen.pushes)
        self.assertEqual([], self.installed())

    def test_delete_removes_only_a_file_the_helper_installed(self):
        self.call('PUT', 'zz_keep', b'keep')
        self.call('PUT', 'zz_gone', b'gone')
        status, payload = self.call('DELETE', 'zz_gone')
        self.assertEqual((200, 'zz_gone'), (status, payload['name']))
        self.assertNotIn('zz_gone.mp4', self.screen.files)
        self.assertIn('zz_keep.mp4', self.screen.files)
        self.assertEqual(['zz_keep'], self.installed())

    def test_a_delete_the_screen_cannot_confirm_keeps_the_name_so_it_can_be_repeated(self):
        # An unreadable screen is not the same as an absent file: reporting
        # success here would strand the file on the screen for good.
        self.call('PUT', 'zz_demo', b'mp4-bytes')
        self.screen.offline = True
        status, payload = self.call('DELETE', 'zz_demo')
        self.assertEqual((502, 'screen_unavailable'), (status, payload['error']))
        self.assertEqual(['zz_demo'], self.installed())
        self.screen.offline = False
        status, payload = self.call('DELETE', 'zz_demo')
        self.assertEqual((200, 'zz_demo'), (status, payload['name']))
        self.assertEqual([], self.installed())
        self.assertNotIn('zz_demo.mp4', self.screen.files)

    def test_a_delete_that_leaves_the_file_on_the_screen_is_reported_and_keeps_the_name(self):
        self.call('PUT', 'zz_demo', b'mp4-bytes')
        self.screen.stubborn = True
        status, payload = self.call('DELETE', 'zz_demo')
        self.assertEqual((502, 'screen_remove_failed'), (status, payload['error']))
        self.assertEqual(['zz_demo'], self.installed())

    def test_an_upload_the_screen_cannot_confirm_is_not_recorded(self):
        self.screen.corrupt = self.screen.offline = True
        status, payload = self.call('PUT', 'zz_demo', b'mp4-bytes')
        self.assertEqual((502, 'screen_unavailable'), (status, payload['error']))
        self.assertEqual([], self.installed())

    def test_a_file_that_does_not_arrive_intact_is_removed_again(self):
        self.screen.corrupt = True
        status, payload = self.call('PUT', 'zz_demo', b'mp4-bytes')
        self.assertEqual((502, 'screen_verify_failed'), (status, payload['error']))
        self.assertNotIn('zz_demo.mp4', self.screen.files)
        self.assertEqual([], self.installed())

    def test_a_body_shorter_than_its_declared_length_is_refused_and_no_thread_is_kept(self):
        self.assertIn(b'400', self.raw_put(100, b'abc'))
        self.assertEqual([], self.screen.pushes)
        self.assertEqual([], self.installed())

    def test_uploads_at_the_same_time_each_keep_their_own_file_and_name(self):
        results = []

        def upload(index):
            results.append(self.call('PUT', 'zz_%d' % index, b'clip-%d' % index)[0])

        threads = [threading.Thread(target=upload, args=(index,)) for index in range(6)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(timeout=20)
        self.assertEqual([200] * 6, results)
        self.assertEqual(['zz_%d' % index for index in range(6)], self.installed())
        self.assertEqual(hashlib.sha256(b'clip-3').hexdigest(), self.screen.files['zz_3.mp4'])

    def test_a_power_cut_while_the_record_is_saved_cannot_leave_it_empty(self):
        self.call('PUT', 'zz_kept', b'keep')
        with patch.object(self.helper.json, 'dump', side_effect=OSError('power cut')):
            with self.assertRaises(OSError):
                self.helper.save_installed(['zz_kept', 'zz_new'])
        self.assertEqual(['zz_kept'], self.installed())
        self.assertEqual([], [name for name in os.listdir(self.folder.name) if name.startswith('.installed-')])

    def test_log_lines_stay_ascii_and_short_whatever_the_client_sends(self):
        instance = self.helper.Handler.__new__(self.helper.Handler)
        instance.client_address = ('127.0.0.1', 4321)
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.log(instance, '"%s" %s %s', '/face/files/\x1b[31m\xff' + 'x' * 500, 200, 'Done')
        line = output.getvalue().strip()
        self.assertTrue(line.startswith('127.0.0.1 '))
        self.assertTrue(line.isascii())
        self.assertNotIn('\x1b', line)
        self.assertLessEqual(len(line), 12 + 200)

    def test_the_token_is_created_readable_by_its_owner_only(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        token = os.path.join(folder.name, 'token')
        permissive = os.umask(0)
        try:
            with patch.object(self.helper, 'TOKEN_FILE', token):
                self.helper.ensure_token()
        finally:
            os.umask(permissive)
        self.assertEqual(0o600, os.stat(token).st_mode & 0o777)
        with open(token) as handle:
            self.assertEqual(64, len(handle.read()))

    def test_the_adb_serial_can_be_overridden_by_an_environment_variable(self):
        with patch.dict(os.environ, {'FACE_HELPER_SCREEN': 'abc123'}):
            board = load_helper()
        seen = []

        def run(cmd, **kwargs):
            seen.append(cmd)
            return subprocess.CompletedProcess(cmd, 0, b'ok', b'')
        self.assertEqual('abc123', board.SCREEN)
        with patch.object(board.subprocess, 'run', side_effect=run):
            board.adb('shell', 'ls')
        self.assertEqual(['adb', '-s', 'abc123', 'shell', 'ls'], seen[0])

    def test_an_adb_call_that_hangs_or_dies_is_answered_instead_of_raised(self):
        # The serial is given, so that the call goes straight to adb: what is
        # tried here is adb hanging, not which devices are connected.
        with patch.dict(os.environ, {'FACE_HELPER_SCREEN': 'abc123'}):
            board = load_helper()
        with patch.object(board.subprocess, 'run', side_effect=subprocess.TimeoutExpired('adb', 10)):
            result = board.adb('shell', 'ls')
        self.assertEqual(board.TIMEOUT_RC, result.returncode)
        with patch.object(board.subprocess, 'run', side_effect=OSError('adb missing')):
            result = board.adb('shell', 'ls')
        self.assertEqual(125, result.returncode)

    def board_with_devices(self, reply):
        """The helper with no serial given, and adb devices answering with `reply`."""
        with patch.dict(os.environ, {'FACE_HELPER_SCREEN': ''}):
            board = load_helper()
        seen = []

        def run(cmd, **kwargs):
            seen.append(cmd)
            if cmd == ['adb', 'devices']:
                return subprocess.CompletedProcess(cmd, 0, reply, b'')
            return subprocess.CompletedProcess(cmd, 0, b'ok', b'')
        patcher = patch.object(board.subprocess, 'run', side_effect=run)
        patcher.start()
        self.addCleanup(patcher.stop)
        return board, seen

    def test_with_no_serial_given_the_one_device_on_the_board_is_used(self):
        board, seen = self.board_with_devices(b'List of devices attached\nf353c153b92a4e98\tdevice\n')
        board.adb('shell', 'ls')
        self.assertEqual([['adb', 'devices'], ['adb', '-s', 'f353c153b92a4e98', 'shell', 'ls']], seen)

    def test_the_devices_are_asked_for_once_and_then_remembered_for_a_while(self):
        board, seen = self.board_with_devices(b'List of devices attached\nf353c153b92a4e98\tdevice\n')
        for _ in range(3):
            board.adb('shell', 'ls')
            board.adb('push', 'a', 'b')
        self.assertEqual(1, sum(1 for cmd in seen if cmd == ['adb', 'devices']))
        self.assertEqual(6, len(seen) - 1)
        board._devices_seen['at'] -= board.DEVICES_CACHE_S + 1
        board.adb('shell', 'ls')
        self.assertEqual(2, sum(1 for cmd in seen if cmd == ['adb', 'devices']))

    def test_with_no_device_connected_nothing_is_sent_and_the_reason_is_given(self):
        board, seen = self.board_with_devices(b'List of devices attached\n')
        result = board.adb('shell', 'ls')
        self.assertEqual((125, b'screen_not_found:no_device_connected'), (result.returncode, result.stderr))
        self.assertEqual([['adb', 'devices']], seen)
        # And that is what a request is answered by, not a bare "unavailable".
        self.assertEqual('screen_not_found:no_device_connected', board.screen_error('screen_unavailable'))

    def test_with_more_than_one_device_none_is_chosen_and_the_setting_to_name_the_screen_is(self):
        board, seen = self.board_with_devices(b'List of devices attached\nscreen123\tdevice\nphone456\tdevice\n')
        result = board.adb('shell', 'ls')
        self.assertEqual((125, b'screen_not_found:several_devices:set_CRUZR_Y1_FACE_HELPER_SCREEN'), (result.returncode, result.stderr))
        self.assertEqual([['adb', 'devices']], seen)
        self.assertEqual('screen_not_found:several_devices:set_CRUZR_Y1_FACE_HELPER_SCREEN', board.screen_error('screen_push_failed'))

    def test_with_the_screen_found_again_a_request_is_answered_by_its_own_error(self):
        board, seen = self.board_with_devices(b'List of devices attached\n')
        board.adb('shell', 'ls')
        board._devices_seen['at'] -= board.DEVICES_CACHE_S + 1
        seen.clear()

        def run(cmd, **kwargs):
            seen.append(cmd)
            listing = b'List of devices attached\nscreen123\tdevice\n' if cmd == ['adb', 'devices'] else b''
            return subprocess.CompletedProcess(cmd, 0 if cmd == ['adb', 'devices'] else 1, listing, b'')
        with patch.object(board.subprocess, 'run', side_effect=run):
            self.assertEqual(1, board.adb('shell', 'ls').returncode)
        self.assertEqual('screen_unavailable', board.screen_error('screen_unavailable'))

    def test_a_device_that_is_offline_or_unauthorised_does_not_count_as_connected(self):
        board, seen = self.board_with_devices(b'List of devices attached\nscreen123\toffline\nphone456\tunauthorized\n')
        result = board.adb('shell', 'ls')
        self.assertEqual(125, result.returncode)
        self.assertEqual([['adb', 'devices']], seen)

    def test_when_asking_for_the_devices_hangs_nothing_is_sent_and_the_next_call_tries_again(self):
        with patch.dict(os.environ, {'FACE_HELPER_SCREEN': ''}):
            board = load_helper()
        seen = []

        def run(cmd, **kwargs):
            seen.append(cmd)
            if len(seen) == 1:
                raise subprocess.TimeoutExpired('adb', 10)
            return subprocess.CompletedProcess(cmd, 0, b'List of devices attached\nscreen123\tdevice\n', b'')
        with patch.object(board.subprocess, 'run', side_effect=run):
            self.assertEqual((125, b'screen_not_found:adb_did_not_answer'), (lambda result: (result.returncode, result.stderr))(board.adb('shell', 'ls')))
            self.assertEqual([['adb', 'devices']], seen)
            board.adb('shell', 'ls')
        self.assertEqual(['adb', '-s', 'screen123', 'shell', 'ls'], seen[2])

    def test_a_hung_screen_produces_a_timeout_reply_not_a_dropped_connection(self):
        def hang(*args, **kwargs):
            return subprocess.CompletedProcess((), self.helper.TIMEOUT_RC, b'', b'')
        with patch.object(self.helper, 'adb', side_effect=hang):
            status, payload = self.call('PUT', 'zz_demo', b'mp4-bytes')
            self.assertEqual((504, 'screen_timeout'), (status, payload['error']))
        with open(self.helper.INSTALLED_FILE, 'w') as handle:
            json.dump(['zz_demo'], handle)
        with patch.object(self.helper, 'adb', side_effect=hang):
            status, payload = self.call('DELETE', 'zz_demo')
            self.assertEqual((504, 'screen_timeout'), (status, payload['error']))
        self.assertEqual(['zz_demo'], self.installed())

    def test_request_time_budgets_stay_below_the_drivers_own_timeout(self):
        self.assertLess(self.helper.REQUEST_BUDGET_S, 30)
        self.assertLessEqual(self.helper.ADB_TIMEOUT, 10)


if __name__ == '__main__':
    unittest.main()

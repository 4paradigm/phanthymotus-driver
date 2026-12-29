"""The step the face card runs on the motion board, against a simulated screen; no hardware, no adb."""
import hashlib
import importlib.util
import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

SOURCE = Path(__file__).resolve().parent.parent / 'face_board' / 'agent.py'


def load_agent():
    spec = importlib.util.spec_from_file_location('face_board_agent', SOURCE)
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


class AgentCase(unittest.TestCase):
    def setUp(self):
        self.agent = load_agent()
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.screen = FakeScreen(self.agent.BUILTIN)
        for item in (patch.object(self.agent, 'STATE_DIR', self.folder.name),
                     patch.object(self.agent, 'INSTALLED_FILE', os.path.join(self.folder.name, 'installed.json')),
                     patch.object(self.agent, 'adb', self.screen.adb)):
            item.start()
            self.addCleanup(item.stop)

    def step(self, name, *arguments, data=b''):
        """One step of the agent, as the driver starts it, with its answer."""
        return self.agent.main(['agent.py', name, *arguments], io.BytesIO(data))

    def upload(self, name, data=b'mp4-bytes', digest=None):
        return self.step('upload', name, hashlib.sha256(data).hexdigest() if digest is None else digest, data=data)

    def delete(self, name):
        return self.step('delete', name)

    def files(self):
        return self.step('files')

    def installed(self):
        return self.agent.installed()

    def left_on_the_board(self):
        return sorted(name for name in os.listdir(self.folder.name) if name.startswith('.incoming'))

    def board_with_devices(self, devices):
        """The agent with `devices` connected to the board, each as (serial, USB port, USB type); the screen is not simulated."""
        agent = load_agent()
        # The agent's own folder, where it keeps its record and a file being uploaded, is the test's.
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        kept = patch.object(agent, 'STATE_DIR', folder.name)
        kept.start()
        self.addCleanup(kept.stop)
        types = {port: kind for _, port, kind in devices}
        listing = 'List of devices attached\n' + ''.join(
            '%s\tdevice usb:%s product:x model:x device:x transport_id:1\n' % (serial, port) for serial, port, _ in devices)
        digest = hashlib.sha256(b'mp4-bytes').hexdigest()
        seen = []

        def run(cmd, **kwargs):
            seen.append(cmd)
            if cmd == ['adb', 'devices', '-l']:
                return subprocess.CompletedProcess(cmd, 0, listing.encode(), b'')
            if cmd[-1].startswith('sha256sum '):
                # The screen confirms the file, as this agent's uploads are written whole.
                return subprocess.CompletedProcess(cmd, 0, (digest + '  screen\n').encode(), b'')
            if cmd[-1].startswith('ls '):
                return subprocess.CompletedProcess(cmd, 0, ('\n'.join(sorted(name + '.mp4' for name in agent.BUILTIN | {'zz_demo'})) + '\n').encode(), b'')
            return subprocess.CompletedProcess(cmd, 0, b'ok', b'')
        for patcher in (patch.object(agent.subprocess, 'run', side_effect=run),
                        patch.object(agent, 'usb_type', side_effect=lambda port: types.get(port, '0000:0000'))):
            patcher.start()
            self.addCleanup(patcher.stop)
        return agent, seen

    def upload_on(self, agent, name='zz_demo'):
        return agent.main(['agent.py', 'upload', name, hashlib.sha256(b'mp4-bytes').hexdigest()], io.BytesIO(b'mp4-bytes'))


class WhatAStepDoes(AgentCase):
    def test_an_upload_is_pushed_to_the_screen_verified_and_recorded(self):
        reply = self.upload('zz_demo')
        self.assertEqual(('zz_demo', hashlib.sha256(b'mp4-bytes').hexdigest(), 9), (reply['name'], reply['sha256'], reply['bytes']))
        self.assertTrue(reply['ok'])
        self.assertEqual(hashlib.sha256(b'mp4-bytes').hexdigest(), self.screen.files['zz_demo.mp4'])
        self.assertEqual(['/oem/resource/zz_demo.mp4'], self.screen.pushes)
        self.assertEqual(['zz_demo'], self.installed())
        # Nothing is left on the board but the record.
        self.assertEqual([], self.left_on_the_board())
        self.assertEqual(['installed.json'], sorted(name for name in os.listdir(self.folder.name) if not name.startswith('.')))

    def test_the_listing_names_the_files_on_the_screen_and_what_the_agent_installed(self):
        self.upload('zz_demo')
        reply = self.files()
        self.assertEqual(sorted(self.agent.BUILTIN) + ['zz_demo'], reply['files'])
        self.assertEqual(['zz_demo'], reply['installed'])
        # How the screen was told out is told too, as far as it is known.
        self.assertIn('screen', reply)

    def test_names_outside_the_rule_and_empty_or_large_files_are_refused(self):
        for name in ('Bad-Name', 'a' * 33, 'a.mp4', 'a/b'):
            with self.subTest(name=name):
                self.assertEqual('file_invalid_name', self.upload(name)['error'])
        for data in (b'', b'x' * (self.agent.MAX_BYTES + 1)):
            with self.subTest(length=len(data)):
                self.assertEqual('file_invalid_size', self.upload('zz_demo', data)['error'])
        self.assertEqual([], self.screen.pushes)
        self.assertEqual([], self.left_on_the_board())

    def test_a_file_that_does_not_match_the_digest_the_driver_sent_is_refused_before_the_screen_is_touched(self):
        reply = self.upload('zz_demo', digest='0' * 64)
        self.assertEqual('file_did_not_arrive_intact', reply['error'])
        self.assertEqual([], self.screen.pushes)
        self.assertEqual([], self.installed())

    def test_the_vendor_animations_cannot_be_overwritten_or_deleted(self):
        self.assertEqual('file_reserved_name', self.upload('e_stop')['error'])
        for name in ('default', 'boot', 'zz_never_uploaded'):
            with self.subTest(name=name):
                self.assertEqual('file_not_installed', self.delete(name)['error'])
        self.assertEqual(17, len(self.screen.files))
        self.assertNotIn('e_stop.mp4', self.screen.pushes)
        self.assertEqual([], self.installed())

    def test_names_in_the_record_that_break_the_rule_are_never_used_in_a_command(self):
        with open(self.agent.INSTALLED_FILE, 'w') as handle:
            json.dump(['zz_kept', 'bad name; rm -rf /', '../elsewhere', '', 5, None], handle)
        self.assertEqual(['zz_kept'], self.installed())
        asked = []
        real = self.agent.adb

        def spy(*args, **kwargs):
            asked.append(args)
            return real(*args, **kwargs)
        with patch.object(self.agent, 'adb', side_effect=spy):
            # A name that breaks the rule is refused before anything is asked of the screen.
            for name in ('bad name; rm -rf /', '../elsewhere', '', 'Bad-Name', 'a.mp4'):
                with self.subTest(name=name):
                    self.assertEqual('file_invalid_name', self.delete(name)['error'])
        self.assertEqual([], asked)
        self.assertEqual(['zz_kept'], self.installed())

    def test_delete_removes_only_a_file_the_agent_installed(self):
        self.upload('zz_keep', b'keep')
        self.upload('zz_gone', b'gone')
        reply = self.delete('zz_gone')
        self.assertEqual((True, 'zz_gone'), (reply['ok'], reply['name']))
        self.assertNotIn('zz_gone.mp4', self.screen.files)
        self.assertIn('zz_keep.mp4', self.screen.files)
        self.assertEqual(['zz_keep'], self.installed())

    def test_a_delete_the_screen_cannot_confirm_keeps_the_name_so_it_can_be_repeated(self):
        # An unreadable screen is not the same as an absent file: reporting
        # success here would strand the file on the screen for good.
        self.upload('zz_demo')
        self.screen.offline = True
        self.assertEqual('screen_unavailable', self.delete('zz_demo')['error'])
        self.assertEqual(['zz_demo'], self.installed())
        self.screen.offline = False
        self.assertTrue(self.delete('zz_demo')['ok'])
        self.assertEqual([], self.installed())
        self.assertNotIn('zz_demo.mp4', self.screen.files)

    def test_a_delete_that_leaves_the_file_on_the_screen_is_reported_and_keeps_the_name(self):
        self.upload('zz_demo')
        self.screen.stubborn = True
        self.assertEqual('screen_remove_failed', self.delete('zz_demo')['error'])
        self.assertEqual(['zz_demo'], self.installed())

    def test_an_upload_the_screen_cannot_confirm_is_not_recorded(self):
        self.screen.corrupt = self.screen.offline = True
        self.assertEqual('screen_unavailable', self.upload('zz_demo')['error'])
        self.assertEqual([], self.installed())

    def test_a_file_that_does_not_arrive_on_the_screen_intact_is_removed_again(self):
        self.screen.corrupt = True
        self.assertEqual('screen_verify_failed', self.upload('zz_demo')['error'])
        self.assertNotIn('zz_demo.mp4', self.screen.files)
        self.assertEqual([], self.installed())
        self.assertEqual([], self.left_on_the_board())

    def test_a_power_cut_while_the_record_is_saved_cannot_leave_it_empty(self):
        self.upload('zz_kept', b'keep')
        with patch.object(self.agent.json, 'dump', side_effect=OSError('power cut')):
            with self.assertRaises(OSError):
                self.agent.save_installed(['zz_kept', 'zz_new'])
        self.assertEqual(['zz_kept'], self.installed())
        self.assertEqual([], [name for name in os.listdir(self.folder.name) if name.startswith('.installed-')])

    def test_a_hung_screen_produces_a_timeout_answer(self):
        def hang(*args, **kwargs):
            return subprocess.CompletedProcess((), self.agent.TIMEOUT_RC, b'', b'')
        with patch.object(self.agent, 'adb', side_effect=hang):
            self.assertEqual('screen_timeout', self.upload('zz_demo')['error'])
            with open(self.agent.INSTALLED_FILE, 'w') as handle:
                json.dump(['zz_demo'], handle)
            self.assertEqual('screen_timeout', self.delete('zz_demo')['error'])
        self.assertEqual(['zz_demo'], self.installed())
        self.assertEqual([], self.left_on_the_board())

    def test_what_goes_wrong_inside_a_step_is_answered_as_a_code(self):
        with patch.object(self.agent, 'upload', side_effect=KeyError('pid')):
            self.assertEqual('agent_failed:KeyError', self.upload('zz_demo')['error'])
        # A step there is no answer for, and a step asked for without its arguments.
        self.assertEqual('agent_failed:KeyError', self.step('no-such-step')['error'])
        self.assertEqual('agent_failed:IndexError', self.step('delete')['error'])

    def test_run_as_a_program_the_agent_answers_with_one_line_of_json(self):
        done = subprocess.run([sys.executable, str(SOURCE), 'files'], capture_output=True, timeout=60)
        lines = done.stdout.decode().splitlines()
        # One line of JSON and nothing else: the driver reads the step's whole output.
        self.assertEqual((1, ''), (len(lines), done.stderr.decode()))
        reply = json.loads(lines[0])
        self.assertIs(bool, type(reply['ok']))
        if not reply['ok']:
            # No adb, or no screen, on whatever machine runs the tests.
            self.assertTrue(reply['error'].startswith('screen_not_found:'), reply)
        done = subprocess.run([sys.executable, str(SOURCE), 'no-such-step'], capture_output=True, timeout=60)
        self.assertEqual({'ok': False, 'error': 'agent_failed:KeyError'}, json.loads(done.stdout.decode()))

    def test_step_time_budgets_stay_below_the_drivers_own_timeout(self):
        self.assertLess(self.agent.STEP_BUDGET_S, 30)
        self.assertLessEqual(self.agent.ADB_TIMEOUT, 10)


class HowTheScreenIsToldOut(AgentCase):
    # What is connected to the board: (adb serial, USB port, USB type).
    SCREEN = ('f353c153b92a4e98', '1-4', '2207:0011')
    PHONE = ('ABCDEF0123', '2-1', '18d1:4ee7')

    def test_the_screen_is_the_device_of_the_screen_s_usb_type(self):
        agent, seen = self.board_with_devices([self.SCREEN, self.PHONE])
        self.upload_on(agent)
        self.assertEqual(['adb', 'devices', '-l'], seen[0])
        # The file goes from the agent's own folder to the screen.
        self.assertEqual(('push', '/oem/resource/zz_demo.mp4'), (seen[1][3], seen[1][5]))
        self.assertEqual(self.SCREEN[0], seen[1][2])
        self.assertTrue(seen[1][4].startswith(os.path.join(agent.STATE_DIR, '.incoming-')))
        # And the listing can tell which rule told the screen out.
        self.assertEqual({'by': 'usb_type', 'usb_port': '1-4'}, agent.main(['agent.py', 'files'], io.BytesIO())['screen'])

    def test_when_no_device_is_of_the_screen_s_usb_type_the_usb_port_tells_it_out(self):
        # A screen of another batch: another USB type, on the port this model of robot has it on.
        agent, seen = self.board_with_devices([('screen456', '1-4', '2207:000c'), self.PHONE])
        self.assertTrue(self.upload_on(agent)['ok'])
        self.assertEqual('screen456', seen[1][2])

    def test_when_more_than_one_device_is_of_the_screen_s_usb_type_the_usb_port_still_tells_it_out(self):
        agent, seen = self.board_with_devices([self.SCREEN, ('screen789', '3-1', '2207:0011'), self.PHONE])
        self.assertTrue(self.upload_on(agent)['ok'])
        self.assertEqual(self.SCREEN[0], seen[1][2])

    def test_when_the_screen_is_the_only_device_it_is_used_even_if_nothing_tells_it_out(self):
        agent, seen = self.board_with_devices([('screen456', '3-1', '2207:000c')])
        self.assertTrue(self.upload_on(agent)['ok'])
        self.assertEqual('screen456', seen[1][2])
        self.assertEqual({'by': 'only_device', 'usb_port': '3-1'}, agent.main(['agent.py', 'files'], io.BytesIO())['screen'])

    def test_with_no_device_connected_nothing_is_sent_and_the_reason_is_given(self):
        agent, seen = self.board_with_devices([])
        self.assertEqual('screen_not_found:no_device_connected', self.upload_on(agent)['error'])
        self.assertEqual([['adb', 'devices', '-l']], seen)

    def test_with_more_than_one_device_none_of_which_is_the_screen_none_is_chosen_and_the_reason_says_so(self):
        agent, seen = self.board_with_devices([self.PHONE, ('PHONE2', '3-1', '18d1:4ee7')])
        self.assertEqual('screen_not_found:none_of_the_devices_is_the_screen', self.upload_on(agent)['error'])
        self.assertEqual([['adb', 'devices', '-l']], seen)

    def test_when_more_than_one_device_looks_like_the_screen_none_is_chosen(self):
        agent, seen = self.board_with_devices([('screen123', '2-1', '2207:0011'), ('screen456', '3-1', '2207:0011')])
        self.assertEqual('screen_not_found:several_devices_look_like_the_screen', self.upload_on(agent)['error'])

    def test_a_device_that_is_offline_or_unauthorised_does_not_count_as_connected(self):
        agent = load_agent()
        seen = []
        listing = b'List of devices attached\nscreen123\toffline usb:1-4\nphone456\tunauthorized usb:2-1\n'

        def run(cmd, **kwargs):
            seen.append(cmd)
            return subprocess.CompletedProcess(cmd, 0, listing if cmd == ['adb', 'devices', '-l'] else b'', b'')
        with patch.object(agent.subprocess, 'run', side_effect=run):
            self.assertEqual('screen_not_found:no_device_connected', self.upload_on(agent)['error'])
        self.assertEqual([['adb', 'devices', '-l']], seen)

    def test_when_the_screen_is_found_again_a_step_is_answered_by_its_own_error(self):
        agent, seen = self.board_with_devices([])
        self.upload_on(agent)
        seen.clear()

        def run(cmd, **kwargs):
            seen.append(cmd)
            listing = b'List of devices attached\nscreen123\tdevice usb:1-4\n' if cmd == ['adb', 'devices', '-l'] else b''
            return subprocess.CompletedProcess(cmd, 0 if cmd == ['adb', 'devices', '-l'] else 1, listing, b'')
        with patch.object(agent.subprocess, 'run', side_effect=run), patch.object(agent, 'usb_type', return_value='2207:0011'):
            # The screen is there now, but it does not answer: that is the error given, not the one from before.
            self.assertEqual('screen_push_failed', self.upload_on(agent)['error'])
            self.assertEqual('screen_unavailable', agent.screen_error('screen_unavailable'))

    def test_when_asking_for_the_devices_hangs_nothing_is_sent_and_the_next_call_tries_again(self):
        agent = load_agent()
        seen = []

        def run(cmd, **kwargs):
            seen.append(cmd)
            if len(seen) == 1:
                raise subprocess.TimeoutExpired('adb', 10)
            if cmd == ['adb', 'devices', '-l']:
                return subprocess.CompletedProcess(cmd, 0, b'List of devices attached\nscreen123\tdevice usb:1-4\n', b'')
            if cmd[-1].startswith('sha256sum '):
                return subprocess.CompletedProcess(cmd, 0, (hashlib.sha256(b'mp4-bytes').hexdigest() + '  screen\n').encode(), b'')
            return subprocess.CompletedProcess(cmd, 0, b'', b'')
        with patch.object(agent.subprocess, 'run', side_effect=run), patch.object(agent, 'usb_type', return_value='2207:0011'):
            self.assertEqual('screen_not_found:adb_did_not_answer', self.upload_on(agent)['error'])
            self.assertEqual([['adb', 'devices', '-l']], seen)
            # The next step asks again, and now finds the screen.
            reply = self.upload_on(agent)
            self.assertEqual((True, 'screen123'), (reply['ok'], seen[2][2]))

    def test_an_adb_call_that_hangs_or_dies_is_answered_instead_of_raising(self):
        agent = load_agent()
        # The screen is known, so that the call goes straight to adb: what is
        # tried here is adb hanging, not which devices are connected.
        with patch.object(agent, 'screen_serial', return_value=('screen123', None)):
            with patch.object(agent.subprocess, 'run', side_effect=subprocess.TimeoutExpired('adb', 10)):
                self.assertEqual(agent.TIMEOUT_RC, agent.adb('shell', 'ls').returncode)
            with patch.object(agent.subprocess, 'run', side_effect=OSError('adb missing')):
                result = agent.adb('shell', 'ls')
            self.assertEqual(125, result.returncode)

    def test_the_usb_type_of_a_port_is_read_from_the_usb_devices_the_board_lists(self):
        agent = load_agent()
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        for port, kind in (('1-4', '2207:0011'), ('2-1', '2bc5:0808')):
            os.makedirs(os.path.join(folder.name, port))
            for name, half in (('idVendor', kind.split(':')[0]), ('idProduct', kind.split(':')[1])):
                with open(os.path.join(folder.name, port, name), 'w') as handle:
                    handle.write(half + '\n')
        with patch.object(agent, 'USB_DEVICES', folder.name):
            # A port with nothing on it, and a name that is not a port at all, give no type.
            self.assertEqual(('2207:0011', '2bc5:0808', '', ''), (agent.usb_type('1-4'), agent.usb_type('2-1'),
                                                                 agent.usb_type('9-9'), agent.usb_type('../1-4')))


if __name__ == '__main__':
    unittest.main()

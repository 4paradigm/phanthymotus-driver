"""Setting the face-file helper up from the driver: what the driver decides, and what its agent does on the board.

The board is pretended for the driver's decisions. The agent is run for real,
on this machine only, with a pretend helper in a temporary home.
"""
import hashlib
import importlib.util
import json
import os
import shutil
import socket
import stat
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import face_helper_setup as setup

# Taken before any test replaces it: the login as the driver really makes it.
REAL_LOGIN = setup._ssh
TOKEN = 'b2' * 32
KEY = b'a key of the driver, never to be printed'
PROGRAM = b'# the helper as this driver ships it\n'
FOLDER = Path(__file__).resolve().parent.parent / 'face_helper'
PRETEND_HELPER = """import os
from http.server import BaseHTTPRequestHandler, HTTPServer
os.makedirs(os.path.expanduser('~/face-helper'), exist_ok=True)
with open(os.path.expanduser('~/face-helper/token'), 'w') as handle:
    handle.write('%s')


class Quiet(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass


HTTPServer((os.environ.get('FACE_HELPER_BIND', '0.0.0.0'), %d), Quiet).serve_forever()
"""


def load(name):
    spec = importlib.util.spec_from_file_location(name, FOLDER / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def free_port():
    probe = socket.socket()
    probe.bind(('127.0.0.1', 0))
    port = probe.getsockname()[1]
    probe.close()
    return port


class PretendBoard:
    """What the driver's logins find on the board: the agent's steps, and the program written there."""

    def __init__(self, program=b'', started=False, port='free', token=TOKEN, comes_up=True):
        self.program, self.started, self.port, self.token = program, started, port, token
        self.comes_up = comes_up
        self.commands, self.steps, self.written = [], [], None

    def found(self):
        return {'digest': hashlib.sha256(self.program).hexdigest() if self.program else 'none',
                'pid': 731 if self.started else '', 'port': self.port, 'token': self.token}

    def __call__(self, command, stdin=None):
        self.commands.append(command)
        if command.startswith('mkdir'):
            self.written = stdin
            self.program = stdin
            return b''
        step = command.split()[2]
        self.steps.append(step)
        if step == 'stop':
            self.started = False
        if step == 'start' and not self.started and self.port == 'free' and self.comes_up:
            self.started = True
            self.port = 'in_use'
        return json.dumps(self.found()).encode()


class BoardCase(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        # The driver's key and the board's identity, as the deployment mounts them.
        self.key = os.path.join(folder.name, 'ssh_key')
        with open(self.key, 'wb') as handle:
            handle.write(KEY)
        os.chmod(self.key, 0o600)
        self.known = os.path.join(folder.name, 'known_hosts')
        with open(self.known, 'w') as handle:
            handle.write('the board as the host knows it\n')
        # The helper's program and, next to it as in the image, the agent.
        self.program = os.path.join(folder.name, 'face_file_helper.py')
        with open(self.program, 'wb') as handle:
            handle.write(PROGRAM)
        with open(os.path.join(folder.name, 'face_file_agent.py'), 'wb') as handle:
            handle.write((FOLDER / 'face_file_agent.py').read_bytes())
        self.board = PretendBoard()
        # What the driver keeps for itself starts out empty: no key entered in
        # the card's settings, and no identity record yet.
        self.stored_key = os.path.join(folder.name, 'kept', 'ssh_key')
        self.stored_known = os.path.join(folder.name, 'kept', 'known_hosts')
        self.logins = []
        for item in (patch.object(setup, 'KEY_FILE', self.key), patch.object(setup, 'KNOWN_HOSTS', self.known),
                     patch.object(setup, 'STORED_KEY', self.stored_key),
                     patch.object(setup, 'STORED_KNOWN_HOSTS', self.stored_known),
                     patch.object(setup, '_ssh', self.login),
                     ):
            item.start()
            self.addCleanup(item.stop)

    def login(self, command, key, identity, stdin=None):
        """The board as the driver's logins find it, noting the key and the identity record each login was given."""
        self.logins.append((key, identity))
        return self.board(command, stdin)

    def reason(self):
        """Why setting the helper up failed; the reason never carries the token or the key."""
        with self.assertRaises(setup.HelperSetupError) as failed:
            setup.ensure_helper(self.program)
        self.assertNotIn(TOKEN, failed.exception.reason)
        self.assertNotIn(KEY.decode(), failed.exception.reason)
        return failed.exception.reason

    def real_login(self):
        """Let the driver log in on the board for real, as far as starting its command."""
        login = patch.object(setup, '_ssh', REAL_LOGIN)
        login.start()
        self.addCleanup(login.stop)

    def through_ssh(self, code, said, printed=b''):
        """Make the logins on the board answer as given; return what was asked of them.

        The login itself is under test here, with only the command it starts replaced.
        """
        self.real_login()
        run = patch.object(setup.subprocess, 'run')
        mocked = run.start()
        self.addCleanup(run.stop)
        mocked.return_value = subprocess.CompletedProcess((), code, printed, said)
        return mocked


class WhatTheDriverDecides(BoardCase):
    def test_nothing_is_done_when_the_helper_is_already_there_and_running(self):
        self.board = PretendBoard(PROGRAM, started=True, port='in_use')
        self.assertEqual(TOKEN, setup.ensure_helper(self.program))
        self.assertEqual((['check'], None), (self.board.steps, self.board.written))

    def test_the_first_time_the_program_is_written_and_the_helper_started(self):
        self.assertEqual(TOKEN, setup.ensure_helper(self.program))
        self.assertEqual((['check', 'start'], PROGRAM, True), (self.board.steps, self.board.written, self.board.started))

    def test_an_older_program_is_stopped_before_the_new_one_is_written(self):
        self.board = PretendBoard(b'# an older helper\n', started=True, port='in_use')
        self.assertEqual(TOKEN, setup.ensure_helper(self.program))
        self.assertEqual((['check', 'stop', 'start'], PROGRAM), (self.board.steps, self.board.written))

    def test_a_current_program_whose_helper_is_not_running_is_started_and_not_written_again(self):
        # For example after a reboot of the motion board.
        self.board = PretendBoard(PROGRAM)
        self.assertEqual(TOKEN, setup.ensure_helper(self.program))
        self.assertEqual((['check', 'start'], None, True), (self.board.steps, self.board.written, self.board.started))

    def test_a_helper_put_on_the_board_by_other_means_is_used_as_it_is(self):
        # It listens on the port, and the helper keeps one token per account.
        self.board = PretendBoard(port='in_use')
        self.assertEqual(TOKEN, setup.ensure_helper(self.program))
        self.assertEqual((False, PROGRAM), (self.board.started, self.board.written))

    def test_something_else_on_the_port_with_no_helper_token_is_reported(self):
        self.board = PretendBoard(port='in_use', token='')
        self.assertEqual('helper_port_in_use', self.reason())

    def test_a_helper_that_does_not_come_up_is_reported(self):
        self.board = PretendBoard(comes_up=False)
        self.assertEqual('helper_did_not_start', self.reason())

    def test_a_program_that_does_not_arrive_whole_is_reported(self):
        whole = self.board

        def losing(command, key, identity, stdin=None):
            if not command.startswith('mkdir'):
                return whole(command, stdin)
            whole.commands.append(command)
            whole.written = stdin[:-1]
            whole.program = whole.written
            return b''
        with patch.object(setup, '_ssh', losing):
            self.assertEqual('helper_program_not_written', self.reason())

    def test_the_program_is_written_where_the_agent_looks_for_it(self):
        setup.ensure_helper(self.program)
        written = [command for command in self.board.commands if command.startswith('mkdir')]
        self.assertEqual(['mkdir -p -m 700 driver-face-helper && cat > ' + load('face_file_agent').PROGRAM], written)


class WhatTheDriverNeedsBeforehand(BoardCase):
    def test_without_the_key_the_board_is_not_asked(self):
        os.remove(self.key)
        self.assertEqual(('driver_key_missing', 'none'), (self.reason(), setup.key_source()))
        self.assertEqual([], self.board.commands)

    def test_a_key_that_others_can_read_is_not_used(self):
        # ssh refuses such a key; the reason says so without a login.
        os.chmod(self.key, 0o644)
        self.assertEqual('driver_key_not_private', self.reason())
        self.assertEqual([], self.board.commands)

    def test_the_identity_record_is_the_one_the_deployment_mounts(self):
        self.assertEqual(TOKEN, setup.ensure_helper(self.program))
        self.assertEqual(self.known, self.logins[0][1])

    def test_the_first_time_the_board_s_identity_is_taken_from_the_board_and_kept(self):
        os.remove(self.known)
        asked = patch.object(setup.subprocess, 'run')
        run = asked.start()
        self.addCleanup(asked.stop)
        run.return_value = subprocess.CompletedProcess((), 0, b'# a comment\n192.168.1.112 ssh-ed25519 AAAAE2\n192.168.1.112 ssh-rsa AAAAB3\n', b'')
        self.assertEqual(TOKEN, setup.ensure_helper(self.program))
        self.assertEqual('ssh-keyscan', run.call_args.args[0][0])
        with open(self.stored_known, 'rb') as handle:
            # Kept as it was said, without the comment.
            self.assertEqual(b'192.168.1.112 ssh-ed25519 AAAAE2\n192.168.1.112 ssh-rsa AAAAB3\n', handle.read())
        # From then on the board is not asked for its identity again.
        run.side_effect = AssertionError('the board was asked for its identity again')
        self.assertEqual(TOKEN, setup.ensure_helper(self.program))
        self.assertEqual(self.stored_known, self.logins[-1][1])

    def test_a_board_that_cannot_be_asked_for_its_identity(self):
        os.remove(self.known)
        run = patch.object(setup.subprocess, 'run')
        mocked = run.start()
        self.addCleanup(run.stop)
        for answer in (subprocess.CompletedProcess((), 1, b'', b''), OSError('no ssh-keyscan'), subprocess.TimeoutExpired('ssh-keyscan', 30)):
            with self.subTest(answer=answer):
                mocked.side_effect = None
                mocked.return_value = None
                if isinstance(answer, Exception):
                    mocked.side_effect = answer
                else:
                    mocked.return_value = answer
                self.assertEqual('board_unreachable', self.reason())
        self.assertFalse(os.path.exists(self.stored_known))

    def test_when_the_driver_cannot_keep_what_it_must(self):
        os.remove(self.known)
        # A folder cannot be made inside a file.
        with patch.object(setup, 'STORED_KNOWN_HOSTS', os.path.join(self.key, 'known_hosts')):
            run = patch.object(setup.subprocess, 'run')
            mocked = run.start()
            self.addCleanup(run.stop)
            mocked.return_value = subprocess.CompletedProcess((), 0, b'192.168.1.112 ssh-ed25519 AAAAE2\n', b'')
            self.assertEqual('driver_store_unwritable', self.reason())

    def test_a_key_entered_in_the_card_s_settings_is_used_before_the_one_the_deployment_mounts(self):
        os.makedirs(os.path.dirname(self.stored_key), mode=0o700)
        with open(self.stored_key, 'wb') as handle:
            handle.write(b'a key entered in the card settings')
        os.chmod(self.stored_key, 0o600)
        self.assertEqual(TOKEN, setup.ensure_helper(self.program))
        self.assertEqual(('card_settings', self.stored_key, self.known), (setup.key_source(), self.logins[0][0], self.logins[0][1]))

    def test_a_key_entered_in_the_card_s_settings_that_others_can_read_is_not_used(self):
        os.makedirs(os.path.dirname(self.stored_key), mode=0o700)
        with open(self.stored_key, 'wb') as handle:
            handle.write(b'a key entered in the card settings')
        os.chmod(self.stored_key, 0o644)
        self.assertEqual('driver_key_not_private', self.reason())

    def test_the_key_the_deployment_mounts_is_told_as_such(self):
        self.assertEqual('deployment', setup.key_source())


class HowTheDriverLogsIn(BoardCase):
    def found_on_board(self, **found):
        return json.dumps(dict({'digest': 'none', 'pid': '', 'port': 'free', 'token': ''}, **found)).encode()

    def test_the_login_uses_only_the_driver_s_key_and_insists_on_the_board_s_identity(self):
        run = self.through_ssh(0, b'', self.found_on_board(digest=hashlib.sha256(PROGRAM).hexdigest(), token=TOKEN, port='in_use'))
        self.assertEqual(TOKEN, setup.ensure_helper(self.program))
        command = run.call_args.args[0]
        self.assertEqual(('ssh', '3rbadm@192.168.1.112'), (command[0], command[-2]))
        for option in ('-i', self.key, 'IdentitiesOnly=yes', 'BatchMode=yes', 'StrictHostKeyChecking=yes',
                       'UserKnownHostsFile=' + self.known):
            self.assertIn(option, command)
        # The agent's program goes to the board on the login's input; nothing is taken from an account.
        self.assertEqual((FOLDER / 'face_file_agent.py').read_bytes(), run.call_args.kwargs['input'])

    def test_the_program_is_sent_to_the_board_as_it_ships_with_the_driver(self):
        run = self.through_ssh(0, b'', self.found_on_board())
        with self.assertRaises(setup.HelperSetupError):
            setup.ensure_helper(self.program)
        written = run.call_args_list[1]
        self.assertEqual('mkdir -p -m 700 driver-face-helper && cat > driver-face-helper/face_file_helper.py', written.args[0][-1])
        self.assertEqual(PROGRAM, written.kwargs['input'])

    def test_what_the_login_could_not_do_is_turned_into_a_reason(self):
        cases = [(255, b'3rbadm@192.168.1.112: Permission denied (publickey,password).\n', 'driver_key_not_authorized'),
                 (255, b'Host key verification failed.\n', 'board_identity_mismatch'),
                 (255, b'@@@@@ WARNING: REMOTE HOST IDENTIFICATION HAS CHANGED! @@@@@\n', 'board_identity_mismatch'),
                 (255, b'ssh: connect to host 192.168.1.112 port 22: Connection timed out\n', 'board_unreachable'),
                 (255, b'ssh: connect to host 192.168.1.112 port 22: Connection refused\n', 'board_unreachable'),
                 (255, b'something else\n', 'ssh_failed:255'),
                 (1, b'', 'ssh_failed:1')]
        run = self.through_ssh(0, b'')
        for code, said, reason in cases:
            with self.subTest(said=said):
                run.return_value = subprocess.CompletedProcess((), code, b'', said)
                self.assertEqual(reason, self.reason())

    def test_a_board_that_does_not_answer_in_time_is_reported(self):
        self.real_login()
        with patch.object(setup.subprocess, 'run', side_effect=subprocess.TimeoutExpired('ssh', 30)):
            self.assertEqual('board_did_not_answer', self.reason())

    def test_an_answer_that_is_not_what_the_agent_would_say_is_reported_without_its_content(self):
        run = self.through_ssh(0, b'')
        for printed in (b'<html>maintenance</html>', json.dumps({'token': TOKEN, 'digest': 5, 'port': 'free'}).encode(),
                        # A reply without the number of the helper's process is not one to go by.
                        json.dumps({'digest': 'none', 'port': 'free', 'token': ''}).encode(),
                        json.dumps({'digest': 'none', 'port': 'free', 'token': '', 'pid': '731'}).encode(),
                        json.dumps([TOKEN]).encode()):
            with self.subTest(printed=printed):
                run.return_value = subprocess.CompletedProcess((), 0, printed, b'')
                self.assertEqual('board_answer_invalid', self.reason())

    def test_nothing_more_than_the_step_the_port_and_the_board_s_address_is_sent_to_the_board(self):
        run = self.through_ssh(0, b'', self.found_on_board(digest=hashlib.sha256(PROGRAM).hexdigest(), token=TOKEN, port='in_use'))
        self.assertEqual(TOKEN, setup.ensure_helper(self.program))
        self.assertEqual('python3 - check 18760 192.168.1.112', run.call_args.args[0][-1])

    def test_every_step_names_the_board_s_own_address_where_the_helper_listens(self):
        run = self.through_ssh(0, b'', self.found_on_board())
        with self.assertRaises(setup.HelperSetupError):
            setup.ensure_helper(self.program)
        self.assertEqual(['python3 - check 18760 192.168.1.112', 'mkdir -p -m 700 driver-face-helper && cat > driver-face-helper/face_file_helper.py',
                          'python3 - start 18760 192.168.1.112'], [call.args[0][-1] for call in run.call_args_list])

    def test_the_board_logged_in_on_is_the_board_the_helper_s_address_names(self):
        try:
            for address, board in (('http://192.168.1.77:18760', '192.168.1.77'), ('http://motion-board:18760', 'motion-board')):
                with patch.dict(os.environ, {'CRUZR_Y1_FACE_HELPER_URL': address}):
                    importlib.reload(setup)
                    self.assertEqual(board, setup.BOARD)
            # An address a login cannot be sent to is refused before anything is tried.
            with patch.dict(os.environ, {'CRUZR_Y1_FACE_HELPER_URL': 'http://not a board:18760'}):
                importlib.reload(setup)
                with self.assertRaises(setup.HelperSetupError) as failed:
                    setup.resolve()
                self.assertEqual('board_address_invalid', failed.exception.reason)
        finally:
            importlib.reload(setup)
        self.assertEqual('192.168.1.112', setup.BOARD)
@unittest.skipUnless(os.path.isdir('/proc'), 'the agent finds processes through /proc')
class WhatTheAgentDoes(unittest.TestCase):
    """The agent for real, on this machine, with a pretend helper in a temporary home."""

    def setUp(self):
        self.agent = load('face_file_agent')
        self.home = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.home, True)
        self.port = free_port()
        program = self.agent.path(self.agent.PROGRAM, self.home)
        os.makedirs(os.path.dirname(program))
        with open(program, 'w') as handle:
            handle.write(PRETEND_HELPER % (TOKEN, self.port))
        self.addCleanup(self.agent.stop, self.port, self.home)
        # The helper keeps its token under the home of whoever runs it, as the real one does.
        environment = patch.dict(os.environ, {'HOME': self.home})
        environment.start()
        self.addCleanup(environment.stop)

    def test_check_on_a_board_where_no_helper_ever_ran(self):
        with open(self.agent.path(self.agent.PROGRAM, self.home), 'rb') as handle:
            digest = hashlib.sha256(handle.read()).hexdigest()
        self.assertEqual({'digest': digest, 'pid': '', 'port': 'free', 'token': ''}, self.agent.state(self.port, self.home))

    def test_start_brings_the_helper_up_apart_from_the_login_and_its_token_is_found(self):
        found = self.agent.start(self.port, self.home)
        self.assertEqual(('in_use', TOKEN, True), (found['port'], found['token'], bool(found['pid'])))
        self.assertTrue(self.agent.listening(self.port))
        # In a session of its own, so that the end of the login that started it does not end it.
        self.assertNotEqual(os.getsid(0), os.getsid(found['pid']))

    def test_start_does_not_start_a_second_helper_while_one_runs(self):
        first = self.agent.start(self.port, self.home)
        again = self.agent.start(self.port, self.home)
        self.assertEqual((first['pid'], first['token']), (again['pid'], again['token']))

    def test_stop_ends_the_helper_the_agent_started(self):
        self.agent.start(self.port, self.home)
        after = self.agent.stop(self.port, self.home)
        self.assertEqual(('', 'free'), (after['pid'], after['port']))
        self.assertFalse(self.agent.listening(self.port))

    def test_the_helper_is_started_with_the_board_s_own_address_to_listen_on(self):
        started = patch.object(self.agent.subprocess, 'Popen')
        popen = started.start()
        self.addCleanup(started.stop)
        popen.return_value.pid = os.getpid()
        with patch.object(self.agent, 'listening', return_value=False), patch.object(self.agent, 'LISTEN_WAIT_S', 0):
            self.agent.start(self.port, self.home)
            self.assertIsNone(popen.call_args_list[0].kwargs['env'])
            os.remove(self.agent.path(self.agent.NOTE, self.home))
            self.agent.start(self.port, self.home, address='192.168.1.112')
        environment = popen.call_args_list[1].kwargs['env']
        self.assertEqual('192.168.1.112', environment['FACE_HELPER_BIND'])
        self.assertEqual(dict(os.environ, FACE_HELPER_BIND='192.168.1.112'), environment)

    def test_the_port_is_looked_at_where_the_helper_was_told_to_listen(self):
        # A helper on one address leaves the same port free on other addresses.
        found = self.agent.start(self.port, self.home, address='127.0.0.1')
        self.assertEqual(('in_use', True), (found['port'], bool(found['pid'])))
        self.assertTrue(self.agent.listening(self.port, '127.0.0.1'))
        after = self.agent.stop(self.port, self.home, address='127.0.0.1')
        self.assertEqual(('', 'free'), (after['pid'], after['port']))

    def test_stop_leaves_processes_that_are_not_the_helper_alone(self):
        look_alike = self.agent.path(self.agent.PROGRAM, self.home) + '.old'
        with open(look_alike, 'w') as handle:
            handle.write('import time\ntime.sleep(60)\n')
        others = [subprocess.Popen(command) for command in ([sys.executable, '-c', 'import time; time.sleep(60)'],
                                                             [sys.executable, look_alike])]
        for other in others:
            self.addCleanup(other.kill)
        self.agent.stop(self.port, self.home)
        self.assertEqual([None, None], [other.poll() for other in others])


    def test_the_helper_is_known_by_what_was_written_down_when_it_was_started(self):
        found = self.agent.start(self.port, self.home)
        with open(self.agent.path(self.agent.NOTE, self.home)) as handle:
            number, started = handle.read().split()
        self.assertEqual((str(found['pid']), self.agent.identity(found['pid'])[0]), (number, started))

    def test_a_process_that_only_has_the_helper_s_number_is_left_alone(self):
        # After a reboot of the board, the number may belong to a process that has nothing to do with the helper.
        other = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'])
        self.addCleanup(other.kill)
        with open(self.agent.path(self.agent.NOTE, self.home), 'w') as handle:
            handle.write('%d 1\n' % other.pid)
        after = self.agent.stop(self.port, self.home)
        self.assertEqual(('', None), (after['pid'], other.poll()))

    def test_what_was_written_down_for_a_helper_that_is_gone_is_not_taken_for_one_that_runs(self):
        # A number that no process has now.
        with open(self.agent.path(self.agent.NOTE, self.home), 'w') as handle:
            handle.write('%d 1\n' % (2 ** 22 + 12345))
        self.assertEqual('', self.agent.state(self.port, self.home)['pid'])
        self.assertEqual([], self.agent.helper_pids(self.home))


@unittest.skipUnless(shutil.which('ssh-keygen'), 'a key that is kept is checked with ssh-keygen')
class AKeyEnteredInTheSettings(unittest.TestCase):
    """The private key a user pastes into the face card's settings, and how the driver keeps it."""

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.made = os.path.join(folder.name, 'made')
        subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', self.made], check=True, capture_output=True)
        with open(self.made) as handle:
            self.text = handle.read()
        with open(self.made + '.pub') as handle:
            self.public = handle.read().split()
        self.stored = os.path.join(folder.name, 'kept')
        self.stored_key = os.path.join(self.stored, 'ssh_key')
        for item in (patch.object(setup, 'STORED_KEY', self.stored_key),
                     patch.object(setup, 'STORED_KNOWN_HOSTS', os.path.join(self.stored, 'known_hosts'))):
            item.start()
            self.addCleanup(item.stop)

    def public_of_kept(self):
        """What ssh says the kept key is, in public."""
        done = subprocess.run(['ssh-keygen', '-y', '-P', '', '-f', self.stored_key], capture_output=True)
        self.assertEqual(0, done.returncode, done.stderr)
        return done.stdout.decode().split()

    def test_a_key_pasted_without_its_line_breaks_is_kept_as_the_key_it_was(self):
        pasted = ' '.join(self.text.split())
        self.assertNotIn('\n', pasted)
        self.assertTrue(setup.store_key(pasted))
        self.assertEqual(self.public, self.public_of_kept())

    def test_the_kept_key_can_be_read_by_the_driver_only(self):
        setup.store_key(self.text)
        self.assertEqual((0o600, 0o700), (stat.S_IMODE(os.stat(self.stored_key).st_mode), stat.S_IMODE(os.stat(self.stored).st_mode)))
        self.assertEqual('card_settings', setup.key_source())

    def test_the_same_key_again_changes_nothing_and_another_key_replaces_it(self):
        self.assertTrue(setup.store_key(self.text))
        self.assertFalse(setup.store_key(' '.join(self.text.split())))
        other = self.made + '.other'
        subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', other], check=True, capture_output=True)
        with open(other) as handle:
            self.assertTrue(setup.store_key(handle.read()))
        with open(other + '.pub') as handle:
            self.assertEqual(handle.read().split(), self.public_of_kept())

    def test_what_is_not_a_private_key_is_refused_and_nothing_is_kept(self):
        for given in ('hello', '-----BEGIN OPENSSH PRIVATE KEY-----', '-----BEGIN CERTIFICATE----- AAAA -----END CERTIFICATE-----',
                      '-----BEGIN RSA PRIVATE KEY----- not base64! -----END RSA PRIVATE KEY-----', '', None, 5):
            with self.subTest(given=given):
                with self.assertRaises(setup.HelperSetupError) as failed:
                    setup.store_key(given)
                self.assertEqual('board_key_not_a_private_key', failed.exception.reason)
        self.assertFalse(os.path.exists(self.stored_key))

    def test_a_key_protected_by_a_passphrase_is_refused_and_nothing_of_it_is_repeated(self):
        locked = self.made + '.locked'
        subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', 'a passphrase', '-f', locked], check=True, capture_output=True)
        with open(locked) as handle:
            locked_text = handle.read()
        with self.assertRaises(setup.HelperSetupError) as failed:
            setup.store_key(locked_text)
        self.assertEqual('board_key_unusable', failed.exception.reason)
        for line in locked_text.splitlines():
            self.assertNotIn(line.strip(), failed.exception.reason)
        self.assertFalse(os.path.exists(self.stored_key))


"""Logging in on the motion board for the face card, and running one step of the agent there.

The board is pretended for what the driver's logins find there. The login
itself is under test with only the command it starts replaced.
"""
import hashlib
import importlib.util
import json
import os
import shlex
import shutil
import stat
import subprocess
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import face_board_login as board

# Taken before any test replaces it: the login as the driver really makes it.
REAL_LOGIN = board._ssh
KEY = b'a key of the driver, never to be printed'
FOLDER = Path(__file__).resolve().parent.parent / 'face_board'
AGENT = (FOLDER / 'agent.py').read_text(encoding='utf-8')
DONE = {'ok': True, 'name': 'zz_demo'}


class PretendBoard:
    """What the driver's logins find on the board: one answer for the step, or a failure of the login."""

    def __init__(self, reply=DONE):
        self.reply = reply
        self.commands, self.inputs = [], []

    def __call__(self, command, key, identity, stdin=b"", timeout=None):
        self.commands.append(command)
        self.inputs.append(stdin)
        if isinstance(self.reply, Exception):
            raise self.reply
        return json.dumps(self.reply).encode()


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
        self.board = PretendBoard()
        # What the driver keeps for itself starts out empty: no key entered in
        # the card's settings, and no identity record yet.
        self.stored_key = os.path.join(folder.name, 'kept', 'ssh_key')
        self.stored_known = os.path.join(folder.name, 'kept', 'known_hosts')
        self.logins = []
        for item in (patch.object(board, 'KEY_FILE', self.key), patch.object(board, 'KNOWN_HOSTS', self.known),
                     patch.object(board, 'STORED_KEY', self.stored_key),
                     patch.object(board, 'STORED_KNOWN_HOSTS', self.stored_known),
                     patch.object(board, '_ssh', self.login)):
            item.start()
            self.addCleanup(item.stop)

    def login(self, command, key, identity, stdin=b"", timeout=None):
        """The board as the driver's logins find it, noting the key and the identity record each login was given."""
        self.logins.append((key, identity))
        return self.board(command, key, identity, stdin)

    def reason(self):
        """Why the board could not be asked; the reason never carries the key."""
        with self.assertRaises(board.BoardError) as failed:
            board.run('files')
        self.assertNotIn(KEY.decode(), failed.exception.reason)
        return failed.exception.reason

    def through_ssh(self, code, printed, said=b''):
        """Make the logins on the board answer as given; return what was asked of them.

        printed is what the board writes as the step's answer, said what the login prints when it fails.
        The login itself is under test here, with only the command it starts replaced.
        """
        login = patch.object(board, '_ssh', REAL_LOGIN)
        login.start()
        self.addCleanup(login.stop)
        run = patch.object(board.subprocess, 'run')
        mocked = run.start()
        self.addCleanup(run.stop)
        mocked.return_value = subprocess.CompletedProcess((), code, printed, said)
        return mocked


class WhatTheDriverNeedsBeforehand(BoardCase):
    def test_without_the_key_the_board_is_not_asked(self):
        os.remove(self.key)
        self.assertEqual(('driver_key_missing', 'none'), (self.reason(), board.key_source()))
        self.assertEqual([], self.board.commands)

    def test_a_key_that_others_can_read_is_not_used(self):
        # ssh refuses such a key; the reason says so without a login.
        os.chmod(self.key, 0o644)
        self.assertEqual('driver_key_not_private', self.reason())
        self.assertEqual([], self.board.commands)

    def test_the_identity_record_is_the_one_the_deployment_mounts(self):
        self.assertEqual(DONE, board.run('delete', 'zz_demo'))
        self.assertEqual(self.known, self.logins[0][1])

    def test_the_first_time_the_board_s_identity_is_taken_from_the_board_and_kept(self):
        os.remove(self.known)
        asked = patch.object(board.subprocess, 'run')
        run = asked.start()
        self.addCleanup(asked.stop)
        run.return_value = subprocess.CompletedProcess((), 0, b'# a comment\n192.168.1.112 ssh-ed25519 AAAAE2\n192.168.1.112 ssh-rsa AAAAB3\n', b'')
        self.assertEqual(DONE, board.run('delete', 'zz_demo'))
        self.assertEqual('ssh-keyscan', run.call_args.args[0][0])
        with open(self.stored_known, 'rb') as handle:
            # Kept as it was said, without the comment.
            self.assertEqual(b'192.168.1.112 ssh-ed25519 AAAAE2\n192.168.1.112 ssh-rsa AAAAB3\n', handle.read())
        # From then on the board is not asked for its identity again.
        run.side_effect = AssertionError('the board was asked for its identity again')
        self.assertEqual(DONE, board.run('delete', 'zz_demo'))
        self.assertEqual(self.stored_known, self.logins[-1][1])

    def test_a_board_that_cannot_be_asked_for_its_identity(self):
        os.remove(self.known)
        run = patch.object(board.subprocess, 'run')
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
        with patch.object(board, 'STORED_KNOWN_HOSTS', os.path.join(self.key, 'known_hosts')):
            run = patch.object(board.subprocess, 'run')
            mocked = run.start()
            self.addCleanup(run.stop)
            mocked.return_value = subprocess.CompletedProcess((), 0, b'192.168.1.112 ssh-ed25519 AAAAE2\n', b'')
            self.assertEqual('driver_store_unwritable', self.reason())

    def test_a_key_entered_in_the_card_s_settings_is_used_before_the_one_the_deployment_mounts(self):
        os.makedirs(os.path.dirname(self.stored_key), mode=0o700)
        with open(self.stored_key, 'wb') as handle:
            handle.write(b'a key entered in the card settings')
        os.chmod(self.stored_key, 0o600)
        self.assertEqual(DONE, board.run('delete', 'zz_demo'))
        self.assertEqual(('card_settings', self.stored_key, self.known), (board.key_source(), self.logins[0][0], self.logins[0][1]))

    def test_a_key_entered_in_the_card_s_settings_that_others_can_read_is_not_used(self):
        os.makedirs(os.path.dirname(self.stored_key), mode=0o700)
        with open(self.stored_key, 'wb') as handle:
            handle.write(b'a key entered in the card settings')
        os.chmod(self.stored_key, 0o644)
        self.assertEqual('driver_key_not_private', self.reason())

    def test_the_key_the_deployment_mounts_is_told_as_such(self):
        self.assertEqual('deployment', board.key_source())


class HowTheDriverAsksTheBoard(BoardCase):
    def said(self, **reply):
        return json.dumps(dict({'ok': True}, **reply)).encode()

    def test_the_login_uses_only_the_driver_s_key_and_insists_on_the_board_s_identity(self):
        run = self.through_ssh(0, self.said(name='zz_demo'))
        self.assertEqual({'ok': True, 'name': 'zz_demo'}, board.run('delete', 'zz_demo'))
        command = run.call_args.args[0]
        self.assertEqual(('ssh', '3rbadm@192.168.1.112'), (command[0], command[-2]))
        for option in ('-i', self.key, 'IdentitiesOnly=yes', 'BatchMode=yes', 'StrictHostKeyChecking=yes',
                       'UserKnownHostsFile=' + self.known, 'GlobalKnownHostsFile=/dev/null'):
            self.assertIn(option, command)
        # Nothing is asked of a terminal, and nothing is printed by the login itself.
        self.assertEqual((), tuple(word for word in command if word in ('-t', '-tt', '-v')))

    def test_the_agent_goes_with_the_step_and_nothing_is_written_to_the_board(self):
        run = self.through_ssh(0, self.said())
        board.run('delete', 'zz_demo')
        # The command the board's shell reads: the agent's whole program, then the step and its arguments.
        self.assertEqual(['python3', '-c', AGENT, 'delete', 'zz_demo'], shlex.split(run.call_args.args[0][-1]))
        self.assertTrue(run.call_args.args[0][-1].startswith("python3 -c '"))
        self.assertNotIn('mkdir', run.call_args.args[0][-1].replace('makedirs', ''))
        self.assertNotIn('cat >', run.call_args.args[0][-1])

    def test_an_upload_sends_its_file_on_the_login_and_nothing_else_does(self):
        run = self.through_ssh(0, self.said())
        board.run('upload', 'zz_demo', hashlib.sha256(b'mp4-bytes').hexdigest(), data=b'mp4-bytes')
        self.assertEqual(b'mp4-bytes', run.call_args.kwargs['input'])
        self.assertEqual(['python3', '-c', AGENT, 'upload', 'zz_demo', hashlib.sha256(b'mp4-bytes').hexdigest()],
                         shlex.split(run.call_args.args[0][-1]))
        run.reset_mock()
        board.run('delete', 'zz_demo')
        self.assertEqual(b'', run.call_args.kwargs['input'])

    def test_an_argument_with_characters_a_shell_reads_is_passed_as_it_was(self):
        run = self.through_ssh(0, self.said())
        board.run('files', "it's a $name `now`; rm -rf /", '')
        self.assertEqual(['python3', '-c', AGENT, 'files', "it's a $name `now`; rm -rf /", ''], shlex.split(run.call_args.args[0][-1]))

    def test_what_the_login_could_not_do_is_turned_into_a_reason(self):
        cases = [(255, b'3rbadm@192.168.1.112: Permission denied (publickey,password).\n', 'driver_key_not_authorized'),
                 (255, b'Host key verification failed.\n', 'board_identity_mismatch'),
                 (255, b'@@@@@ WARNING: REMOTE HOST IDENTIFICATION HAS CHANGED! @@@@@\n', 'board_identity_mismatch'),
                 (255, b'ssh: connect to host 192.168.1.112 port 22: Connection timed out\n', 'board_unreachable'),
                 (255, b'ssh: connect to host 192.168.1.112 port 22: Connection refused\n', 'board_unreachable'),
                 (255, b'something else\n', 'ssh_failed:255'),
                 # The step itself came to an end on the board without an answer.
                 (1, b'Traceback (most recent call last):\n', 'ssh_failed:1'),
                 (127, b'python3: not found\n', 'ssh_failed:127')]
        run = self.through_ssh(0, b'')
        for code, said, reason in cases:
            with self.subTest(said=said):
                run.return_value = subprocess.CompletedProcess((), code, b'', said)
                self.assertEqual(reason, self.reason())

    def test_a_board_that_does_not_answer_in_time_is_reported(self):
        with patch.object(board, '_ssh', REAL_LOGIN), patch.object(board.subprocess, 'run', side_effect=subprocess.TimeoutExpired('ssh', 30)):
            self.assertEqual('board_did_not_answer', self.reason())

    def test_an_answer_that_is_not_what_the_agent_would_say_is_reported_without_its_content(self):
        run = self.through_ssh(0, b'')
        for printed in (b'<html>maintenance</html>', b'{"ok": "yes"}', json.dumps([]).encode(), json.dumps({'ok': True, 1: 2}).encode() + b'\n{',
                        json.dumps({'ok': False}).encode(), json.dumps({'ok': False, 'error': ''}).encode(),
                        json.dumps({'ok': False, 'error': 5}).encode()):
            with self.subTest(printed=printed):
                run.return_value = subprocess.CompletedProcess((), 0, printed, b'')
                self.assertEqual('board_answer_invalid', self.reason())

    def test_a_step_that_could_not_be_done_is_told_by_the_agent_s_own_code(self):
        self.board = PretendBoard({'ok': False, 'error': 'screen_not_found:no_device_connected'})
        with self.assertRaises(board.AgentError) as failed:
            board.run('upload', 'zz_demo', '0' * 64, data=b'mp4-bytes')
        self.assertEqual('screen_not_found:no_device_connected', failed.exception.reason)
        # The one login was made for that step alone.
        self.assertEqual(['upload'], [shlex.split(command)[3] for command in self.board.commands])

    def test_a_step_ends_before_the_tool_call_budget_runs_out(self):
        self.assertLess(board.STEP_TIMEOUT_S, 60)
        self.assertLess(25, board.STEP_TIMEOUT_S)

    def test_the_whole_step_has_one_budget(self):
        run = self.through_ssh(0, self.said())
        board.run('delete', 'zz_demo')
        spent = run.call_args.kwargs['timeout']
        self.assertTrue(0 < spent <= board.STEP_TIMEOUT_S)
        self.assertGreater(spent, board.STEP_TIMEOUT_S - 5)

    def test_the_first_connection_asks_for_the_board_s_identity_within_the_same_budget(self):
        os.remove(self.known)
        run = self.through_ssh(0, self.said())
        board.run('delete', 'zz_demo')
        asked, logged_in = [call.kwargs['timeout'] for call in run.call_args_list]
        self.assertEqual('ssh-keyscan', run.call_args_list[0].args[0][0])
        self.assertTrue(0 < logged_in <= asked <= board.STEP_TIMEOUT_S)

    def test_what_is_left_of_the_budget_is_all_a_login_may_take(self):
        run = self.through_ssh(0, self.said())
        with patch.object(board, '_ssh', REAL_LOGIN):
            board._ssh('true', self.key, self.known, b'', timeout=board.remaining(time.monotonic() + 0.5))
        self.assertTrue(0 < run.call_args.kwargs['timeout'] <= 0.5)
        with self.assertRaisesRegex(board.BoardError, 'board_did_not_answer'):
            board.run('files', deadline=time.monotonic() - 1)
        self.assertEqual(1, run.call_count)

    def test_the_board_logged_in_on_is_the_one_the_setting_names(self):
        try:
            for address in ('192.168.1.77', 'motion-board'):
                with patch.dict(os.environ, {'CRUZR_Y1_FACE_BOARD': address}):
                    importlib.reload(board)
                    self.assertEqual(address, board.BOARD)
            # An address a login cannot be sent to is refused before anything is tried.
            with patch.dict(os.environ, {'CRUZR_Y1_FACE_BOARD': 'not a board'}):
                importlib.reload(board)
                with self.assertRaises(board.BoardError) as failed:
                    board.resolve()
                self.assertEqual('board_address_invalid', failed.exception.reason)
        finally:
            with patch.dict(os.environ, {'CRUZR_Y1_FACE_BOARD': '192.168.1.112'}):
                importlib.reload(board)
        self.assertEqual('192.168.1.112', board.BOARD)


class TheCommandAsTheBoardWouldRunIt(unittest.TestCase):
    def test_the_command_runs_under_a_shell_and_the_agent_answers(self):
        """The whole way, with only the network left out: the command is given to a shell as ssh gives it to the board's."""
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        key = os.path.join(folder.name, 'ssh_key')
        with open(key, 'wb') as handle:
            handle.write(KEY)
        os.chmod(key, 0o600)
        known = os.path.join(folder.name, 'known_hosts')
        with open(known, 'w') as handle:
            handle.write('the board as the host knows it\n')
        seen = {}

        def shell(command, key, identity, stdin=b"", timeout=None):
            seen['command'] = command
            # No adb on the machine that runs the tests, as a rule: the step then says it found no screen.
            done = subprocess.run(['sh', '-c', command], input=stdin, capture_output=True, timeout=120,
                                  env=dict(os.environ, HOME=folder.name))
            return done.stdout
        with patch.object(board, 'KEY_FILE', key), patch.object(board, 'KNOWN_HOSTS', known), \
                patch.object(board, 'STORED_KEY', os.path.join(folder.name, 'kept', 'ssh_key')), \
                patch.object(board, 'STORED_KNOWN_HOSTS', os.path.join(folder.name, 'kept', 'known_hosts')), \
                patch.object(board, '_ssh', shell):
            with self.assertRaises(board.AgentError) as failed:
                board.run('files')
            self.assertIn(failed.exception.reason, ('screen_not_found:adb_did_not_answer', 'screen_not_found:no_device_connected'))
            # The record the agent keeps is in the account's own folder, which here is the test's.
            self.assertFalse(os.path.exists(os.path.join(folder.name, 'face-board')))
        self.assertTrue(seen['command'].startswith("python3 -c '"))


class WhenTheBoardDoesNotTakeTheStoredKey(BoardCase):
    """A key pasted in the card's settings that the board refuses must not shut the deployment's key out."""

    def keep_a_stored_key(self):
        os.makedirs(os.path.dirname(self.stored_key), mode=0o700)
        with open(self.stored_key, 'wb') as handle:
            handle.write(b'a key entered in the card settings')
        os.chmod(self.stored_key, 0o600)

    def answering(self, *answers):
        """Make each login answer as given, in order: an exception is raised, anything else is the step's answer."""
        self.board.reply = None
        answers = list(answers)
        self.timeouts = []

        def login(command, key, identity, stdin=b"", timeout=None):
            self.logins.append((key, identity))
            self.timeouts.append(timeout)
            first = answers.pop(0)
            if isinstance(first, Exception):
                raise first
            return json.dumps(first).encode()
        return patch.object(board, '_ssh', login)

    def test_the_key_the_deployment_mounts_is_tried_next(self):
        self.keep_a_stored_key()
        with self.answering(board.BoardError('driver_key_not_authorized'), DONE):
            self.assertEqual(DONE, board.run('delete', 'zz_demo'))
        # The second login was made with the deployment's key, not with the one from the settings.
        self.assertEqual([self.stored_key, self.key], [key for key, _ in self.logins])
        self.assertEqual('card_settings', board.key_source())
        # The second login gets what is left of the one budget of the step, not a budget of its own.
        self.assertTrue(0 < self.timeouts[1] <= self.timeouts[0] <= board.STEP_TIMEOUT_S)

    def check(self, prepare, answered, reason):
        self.keep_a_stored_key()
        prepare()
        with self.answering(board.BoardError(answered)):
            with self.assertRaises(board.BoardError) as failed:
                board.run('delete', 'zz_demo')
        self.assertEqual(reason, failed.exception.reason)
        self.assertEqual(1, len(self.logins))

    def test_nothing_is_tried_again_without_a_deployment_key(self):
        self.check(lambda: os.remove(self.key), 'driver_key_not_authorized', 'driver_key_not_authorized')

    def test_nothing_is_tried_again_when_the_board_could_not_be_reached(self):
        # The key was not refused: the board simply did not answer.
        self.check(lambda: None, 'board_unreachable', 'board_unreachable')

    def test_a_deployment_key_that_others_can_read_is_not_tried(self):
        self.check(lambda: os.chmod(self.key, 0o644), 'driver_key_not_authorized', 'driver_key_not_private')

    def test_the_deployment_s_own_key_is_not_tried_twice(self):
        with self.answering(board.BoardError('driver_key_not_authorized')):
            with self.assertRaises(board.BoardError) as failed:
                board.run('delete', 'zz_demo')
        self.assertEqual('driver_key_not_authorized', failed.exception.reason)
        self.assertEqual(1, len(self.logins))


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
        for item in (patch.object(board, 'STORED_KEY', self.stored_key),
                     patch.object(board, 'STORED_KNOWN_HOSTS', os.path.join(self.stored, 'known_hosts'))):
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
        self.assertTrue(board.store_key(pasted))
        self.assertEqual(self.public, self.public_of_kept())

    def test_the_kept_key_can_be_read_by_the_driver_only(self):
        board.store_key(self.text)
        self.assertEqual((0o600, 0o700), (stat.S_IMODE(os.stat(self.stored_key).st_mode), stat.S_IMODE(os.stat(self.stored).st_mode)))
        self.assertEqual('card_settings', board.key_source())

    def test_the_same_key_again_changes_nothing_and_another_key_replaces_it(self):
        self.assertTrue(board.store_key(self.text))
        self.assertFalse(board.store_key(' '.join(self.text.split())))
        other = self.made + '.other'
        subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', other], check=True, capture_output=True)
        with open(other) as handle:
            self.assertTrue(board.store_key(handle.read()))
        with open(other + '.pub') as handle:
            self.assertEqual(handle.read().split(), self.public_of_kept())

    def test_what_is_not_a_private_key_is_refused_and_nothing_is_kept(self):
        for given in ('hello', '-----BEGIN OPENSSH PRIVATE KEY-----', '-----BEGIN CERTIFICATE----- AAAA -----END CERTIFICATE-----',
                      '-----BEGIN RSA PRIVATE KEY----- not base64! -----END RSA PRIVATE KEY-----', '', None, 5):
            with self.subTest(given=given):
                with self.assertRaises(board.BoardError) as failed:
                    board.store_key(given)
                self.assertEqual('board_key_not_a_private_key', failed.exception.reason)
        self.assertFalse(os.path.exists(self.stored_key))

    def test_a_key_protected_by_a_passphrase_is_refused_and_nothing_of_it_is_repeated(self):
        locked = self.made + '.locked'
        subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', 'a passphrase', '-f', locked], check=True, capture_output=True)
        with open(locked) as handle:
            locked_text = handle.read()
        with self.assertRaises(board.BoardError) as failed:
            board.store_key(locked_text)
        self.assertEqual('board_key_unusable', failed.exception.reason)
        for line in locked_text.splitlines():
            self.assertNotIn(line.strip(), failed.exception.reason)
        self.assertFalse(os.path.exists(self.stored_key))


if __name__ == '__main__':
    unittest.main()

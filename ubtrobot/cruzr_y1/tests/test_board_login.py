"""The key behind the teach card's gear: kept for the driver only, never repeated, checked against the board."""
import json
import os
import shutil
import stat
import subprocess
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import board_login
from cards import MotionGate
from canvas_lifecycle import CanvasCard
from teach import TeachCard


@unittest.skipUnless(shutil.which('ssh-keygen'), 'ssh-keygen is not installed')
class BoardKeyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.keys = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.keys.cleanup)
        for name, phrase in (('one', ''), ('two', ''), ('locked', 'a phrase')):
            subprocess.run(['ssh-keygen', '-q', '-t', 'rsa', '-b', '2048', '-N', phrase, '-C', '', '-f',
                            os.path.join(cls.keys.name, name)], check=True, stdin=subprocess.DEVNULL)

    def key(self, name='one'):
        with open(os.path.join(self.keys.name, name)) as stream:
            return stream.read()

    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.path = os.path.join(root.name, 'login', 'ssh_key')
        self.known = os.path.join(root.name, 'login', 'known_hosts')
        for name, value in (('STORED_KEY', self.path), ('STORED_KNOWN_HOSTS', self.known)):
            patcher = patch.object(board_login, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.worker = Mock()
        self.card = TeachCard({'data_dir': root.name}, self.worker, MotionGate(), notify=Mock())

    def save(self, text, **check):
        with patch.object(board_login, 'check', **check) as asked:
            reply = self.card.dispatch('config', {'board_key': text})
        self.assertNotIn(text.strip()[40:80] or 'nothing', json.dumps(reply))
        return reply, asked

    def test_the_gear_shows_a_masked_field_that_is_never_packed_or_filled_in(self):
        definition = CanvasCard(self.card).get_tool()
        for schema in ('inputSchema', 'configSchema'):
            field = definition[schema]['properties']['board_key']
            self.assertEqual(('password', True), (field['format'], field['x-sensitive']))
            self.assertNotIn('default', field)
        self.assertNotIn('board_key', definition['inputSchema'].get('required', []))

    def test_a_key_is_kept_for_the_driver_only_and_tried_once(self):
        reply, asked = self.save(self.key())
        self.assertEqual({'state': 'completed', 'board_key_saved': True, 'board_login': 'ok'}, reply)
        asked.assert_called_once()
        self.assertEqual(0o600, stat.S_IMODE(os.stat(self.path).st_mode))
        # Sent again at every start: nothing new, so the board is not asked.
        reply, asked = self.save(self.key())
        asked.assert_not_called()
        self.assertTrue(self.card.dispatch('info', {})['board_key_saved'])
        self.worker.call.assert_not_called()

    def test_a_key_pasted_without_line_breaks_is_the_same_key(self):
        self.save(self.key())
        with open(self.path) as stream:
            kept = stream.read()
        self.assertFalse(board_login.store_key(self.key().replace('\n', ' ')))
        with open(self.path) as stream:
            self.assertEqual(kept, stream.read())

    def test_what_cannot_be_used_is_refused_and_the_kept_key_stays(self):
        self.save(self.key())
        for text, reason in (('not a key', 'board_key_not_a_private_key'), (self.key('locked'), 'board_key_unusable')):
            reply, asked = self.save(text)
            self.assertEqual(('error', 'board_key_rejected:' + reason), (reply['state'], reply['error']))
            asked.assert_not_called()
        self.assertFalse(board_login.store_key(self.key()))

    def test_an_empty_field_keeps_the_key(self):
        self.assertEqual({'state': 'idle', 'board_key_saved': False}, self.card.dispatch('config', {}))
        self.save(self.key())
        self.assertEqual({'state': 'idle', 'board_key_saved': True}, self.card.dispatch('config', {'board_key': ' '}))

    def test_the_answer_of_the_board_is_told(self):
        reply, _ = self.save(self.key(), side_effect=board_login.BoardError('board_unreachable'))
        self.assertEqual(('completed', 'board_unreachable'), (reply['state'], reply['board_login']))
        reply, _ = self.save(self.key('two'), side_effect=board_login.BoardError('driver_key_not_authorized'))
        self.assertEqual('board_key_rejected:not_accepted_by_the_board', reply['error'])
        self.assertFalse(board_login.store_key(self.key()))  # the first key is back

    def test_a_first_key_the_board_refuses_is_not_kept(self):
        for _ in range(2):  # refused again at the next start, not taken for a saved one
            reply, _asked = self.save(self.key(), side_effect=board_login.BoardError('driver_key_not_authorized'))
            self.assertEqual('error', reply['state'])
            self.assertFalse(board_login.key_present())

    def test_login_uses_the_kept_key_and_insists_on_the_board_s_identity(self):
        with self.assertRaisesRegex(board_login.BoardError, 'board_key_missing'):
            board_login.check()
        board_login.store_key(self.key())
        answers = [SimpleNamespace(returncode=0, stdout=b'# note\n192.168.1.112 ssh-ed25519 AAAA\n', stderr=b''),
                   SimpleNamespace(returncode=255, stdout=b'', stderr=b'Permission denied (publickey).')]
        with patch.object(board_login.subprocess, 'run', side_effect=answers) as run:
            with self.assertRaisesRegex(board_login.BoardError, 'driver_key_not_authorized'):
                board_login.check()
        command = run.call_args.args[0]
        self.assertEqual(self.path, command[command.index('-i') + 1])
        for option in ('StrictHostKeyChecking=yes', 'BatchMode=yes', 'UserKnownHostsFile=' + self.known):
            self.assertIn(option, command)
        os.chmod(self.path, 0o644)
        with self.assertRaisesRegex(board_login.BoardError, 'board_key_not_private'):
            board_login.check()

    def test_restart_arm_app_waits_for_the_ready_log(self):
        replies = [
            SimpleNamespace(returncode=0, stdout=b'', stderr=b''),
            SimpleNamespace(returncode=0, stdout=b'2026-04-28T03:59:00Z\n', stderr=b''),
            SimpleNamespace(returncode=0, stdout=b'starting\n', stderr=b''),
            SimpleNamespace(returncode=0, stdout=b'Components in robot are ready to enter the task loop\n', stderr=b''),
        ]
        commands = []
        def ssh(command):
            commands.append(command)
            return ['ssh', command]
        with patch.object(board_login, 'ssh_command', side_effect=ssh), \
                patch.object(board_login.subprocess, 'run', side_effect=replies) as run, \
                patch.object(board_login.time, 'sleep'):
            self.assertTrue(board_login.restart_arm_app())
        self.assertEqual(4, run.call_count)
        self.assertIn('docker restart', commands[0])
        self.assertIn('docker logs --since 2026-04-28T03:59:00Z', commands[2])


if __name__ == '__main__':
    unittest.main()

"""The board key is provisioned on the robot host; the card only reads it."""
import os
import shutil
import subprocess
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import board_login


@unittest.skipUnless(shutil.which('ssh-keygen'), 'ssh-keygen is not installed')
class BoardLoginTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.keys = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.keys.cleanup)
        subprocess.run(['ssh-keygen', '-q', '-t', 'rsa', '-b', '2048', '-N', '', '-C', '',
                        '-f', os.path.join(cls.keys.name, 'key')], check=True, stdin=subprocess.DEVNULL)

    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.path = os.path.join(root.name, 'login', 'ssh_key')
        self.known = os.path.join(root.name, 'login', 'known_hosts')
        for name, value in (('STORED_KEY', self.path), ('STORED_KNOWN_HOSTS', self.known)):
            patcher = patch.object(board_login, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def install_key(self):
        os.makedirs(os.path.dirname(self.path), mode=0o700, exist_ok=True)
        shutil.copyfile(os.path.join(self.keys.name, 'key'), self.path)
        os.chmod(self.path, 0o600)

    def test_the_key_is_read_from_the_host_path(self):
        self.assertFalse(board_login.key_present())
        with self.assertRaisesRegex(board_login.BoardError, 'board_key_missing'):
            board_login.check()
        self.install_key()
        self.assertTrue(board_login.key_present())

    def test_login_uses_the_fixed_key_and_insists_on_the_board_s_identity(self):
        self.install_key()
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

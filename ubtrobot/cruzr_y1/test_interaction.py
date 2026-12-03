"""Tablet fixed command bridge, no ADB device or audio playback required."""
import base64
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

PATH = Path(__file__).parent/'deploy/android_worker.py'
spec = importlib.util.spec_from_file_location('android_worker_offline', PATH)
worker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(worker)


class InteractionTests(unittest.TestCase):
    def test_info_never_exposes_android_battery_as_robot_battery(self):
        with patch.object(worker, 'adb', return_value='actual_device') as adb:
            result = worker.dispatch('android.info', {})
        self.assertNotIn('battery', result)
        self.assertFalse(result['volume_control']['available'])
        self.assertFalse(any('dumpsys' in c.args for c in adb.call_args_list))

    def test_removed_screen_and_wav_actions_are_not_exposed(self):
        with patch.object(worker, 'adb') as adb:
            for method in ('screen.capture', 'screen.brightness', 'speaker.play_wav', 'shell'):
                with self.assertRaises(ValueError):
                    worker.dispatch(method, {})
            adb.assert_not_called()

    def test_pcm_session_sequence_and_lease(self):
        import time
        playback = worker.PcmPlayback()
        playback.session = 'a'*32
        playback.process = Mock()
        playback.process.poll.return_value = None
        with self.assertRaises(ValueError):
            playback.call('push', {'session': 'b'*32, 'sequence': 0})
        with self.assertRaises(ValueError):
            playback.call('push', {'session': 'a'*32, 'sequence': 1})
        playback.call('push', {'session': 'a'*32, 'sequence': 0,
                              'pcm_b64': base64.b64encode(b'00'*160).decode()})
        self.assertEqual(b'00'*160, playback.buffer.get_nowait())
        self.assertGreater(playback.last, time.monotonic()-1)
        for raw in (b'x', b'00'*1601):
            with self.assertRaises(ValueError):
                playback.call('push', {'session': 'a'*32, 'sequence': 1,
                    'pcm_b64': base64.b64encode(raw).decode()})
        playback.last = time.monotonic()-3
        with self.assertRaises(TimeoutError):
            playback._write(b'00')

    def test_standard_pcm_card_ignores_eof_and_rejects_stale_session(self):
        from interaction import SpeakerPlugin, EOF
        from types import SimpleNamespace
        card = SpeakerPlugin('test', None)
        card.session = 'current'
        self.assertEqual('audio/pcm-16k', card.get_tool()['topic_in'][0]['format'])
        card._chunk(SimpleNamespace(data=EOF, format='audio/pcm-16k'), 'current')
        card._chunk(SimpleNamespace(data=b'00', format='audio/pcm-16k'), 'old')
        self.assertTrue(card.buffer.empty())
        card._chunk(SimpleNamespace(data=b'00'*160, format='pcm_16k_16bit_mono'), 'current')
        self.assertEqual(b'00'*160, card.buffer.get_nowait())
        card._chunk(SimpleNamespace(data=b'x', format='audio/pcm-16k'), 'current')
        self.assertTrue(card.event.is_set())
        self.assertEqual('error', card.dispatch('start', {})['state'])

    def test_model_is_fixed_read_only_ssh_command_and_pinned_host_check(self):
        with patch.object(worker.subprocess, 'run', return_value=Mock(stdout=b'<robot/>')) as run:
            result = worker.dispatch('robot.model', {'path': '/etc/shadow'})
        args = run.call_args.args[0]
        self.assertIn('StrictHostKeyChecking=yes', args)
        self.assertIn('3rbadm@192.168.1.112', args)
        self.assertIn('avatar_v1.urdf', args[-1])
        self.assertNotIn('/etc/shadow', ' '.join(args))
        self.assertFalse(result['meshes_available'])

    def test_android_installer_finds_shared_logsafe_in_source_bundle(self):
        import os
        import subprocess
        import tempfile
        import shutil
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root/'driver/deploy').mkdir(parents=True)
            (root/'common').mkdir()
            (root/'common/logsafe.py').write_text('# fixture shared logsafe\n')
            (root/'bin').mkdir()
            for name in ('adb', 'systemctl'):
                script = root/'bin'/name
                script.write_text('#!/bin/sh\nexit 0\n')
                script.chmod(0o755)
            shutil.copy(PATH.parent/'install_android.sh', root/'driver/deploy/install_android.sh')
            shutil.copy(PATH, root/'driver/deploy/android_worker.py')
            env = {**os.environ, 'HOME': str(root/'home'), 'PATH': str(root/'bin')+':'+os.environ['PATH']}
            result = subprocess.run(['bash', str(root/'driver/deploy/install_android.sh')], env=env, capture_output=True, text=True)
            self.assertEqual(0, result.returncode, result.stderr)
            self.assertTrue((root/'home/.local/share/phanthy-cruzr-y1-android/common/logsafe.py').is_file())
            unit = (root/'home/.config/systemd/user/cruzr-y1-android.service').read_text()
            self.assertIn('ExecStart=/usr/bin/python3 %h/', unit)

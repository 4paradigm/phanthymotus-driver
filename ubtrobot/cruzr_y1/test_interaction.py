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
    def test_removed_screen_and_wav_actions_are_not_exposed(self):
        with patch.object(worker, 'adb') as adb:
            for method in ('screen.capture', 'screen.brightness', 'speaker.play_wav', 'shell', 'robot.model', 'android.info'):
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
            (root/'credentials').mkdir()
            env = {**os.environ, 'CRUZR_Y1_AUDIO_TOKEN_FILE':str(root/'credentials/audio.token'), 'HOME': str(root/'home'), 'PATH': str(root/'bin')+':'+os.environ['PATH']}
            result = subprocess.run(['bash', str(root/'driver/deploy/install_android.sh')], env=env, capture_output=True, text=True)
            self.assertEqual(0, result.returncode, result.stderr)
            self.assertTrue((root/'home/.local/share/phanthy-cruzr-y1-android/common/logsafe.py').is_file())
            unit = (root/'home/.config/systemd/user/cruzr-y1-android.service').read_text()
            self.assertIn('ExecStart=/usr/bin/python3 %h/', unit)
            self.assertIn('LoadCredential=audio-token:',unit)
            token=root/'home/.local/share/phanthy-cruzr-y1-android/audio.token'
            self.assertEqual(0o600,token.stat().st_mode & 0o777)
            self.assertEqual(64,len(token.read_text().strip()))
            self.assertEqual(token.read_bytes(),(root/'credentials/audio.token').read_bytes())
            self.assertNotIn(token.read_text().strip(),result.stdout+result.stderr)
            before=token.read_bytes()
            subprocess.run(['bash',str(root/'driver/deploy/install_android.sh')],env=env,check=True,capture_output=True)
            self.assertEqual(before,token.read_bytes())

"""Tablet fixed command bridge, no ADB device or audio playback required."""
import base64
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

PATH = Path(__file__).resolve().parents[1]/'deploy/android_worker.py'
spec = importlib.util.spec_from_file_location('android_worker_offline', PATH)
worker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(worker)


class InteractionTests(unittest.TestCase):
    def test_audio_start_reconnects_only_fixed_authorized_device(self):
        from types import SimpleNamespace as Result
        with patch.object(worker.subprocess,'run',side_effect=[
            Result(returncode=1,stdout=b''),Result(returncode=0,stdout=b'connected'),
            Result(returncode=0,stdout=b'device\n')]) as run:
            worker.ensure_adb_connection()
            self.assertEqual([[worker.ADB,'-s',worker.SERIAL,'get-state'],
                              [worker.ADB,'connect',worker.SERIAL],
                              [worker.ADB,'-s',worker.SERIAL,'get-state']],
                             [c.args[0] for c in run.call_args_list])
        with patch.object(worker.subprocess,'run',return_value=Result(returncode=0,stdout=b'device\n')) as run:
            worker.ensure_adb_connection();self.assertEqual(1,run.call_count)
        with patch.object(worker.subprocess,'run',return_value=Result(returncode=1,stdout=b'')) as run:
            with self.assertRaisesRegex(RuntimeError,'android_adb_unavailable'):worker.ensure_adb_connection()
            self.assertEqual(3,run.call_count)

    def test_status_never_blocks_pcm_push_on_an_adb_route_query(self):
        playback=worker.PcmPlayback();playback.session='a'*32
        playback.process=Mock();playback.process.poll.return_value=None
        with patch.object(playback,'_route',side_effect=AssertionError('status must not run ADB')):
            result=playback.call('status',{})
        self.assertTrue(result['alive'])
        self.assertEqual('configured_and_verified_at_start',result['route_basis'])

    def test_status_lock_cannot_drop_incoming_pcm(self):
        import threading
        from types import SimpleNamespace
        from interaction import SpeakerPlugin
        card=SpeakerPlugin('test',None);card.session='current'
        held,release=threading.Event(),threading.Event()
        def status():
            with card.lock:held.set();release.wait(2)
        thread=threading.Thread(target=status);thread.start()
        try:
            self.assertTrue(held.wait(1))
            card._chunk(SimpleNamespace(data=b'00'*1024,format='audio/pcm-16k'),'current')
            self.assertEqual(b'00'*1024,card.buffer.get_nowait())
        finally:release.set();thread.join(2)

    def test_arbitrary_chunk_boundaries_do_not_insert_silence_into_speech(self):
        import struct,time
        playback=worker.PcmPlayback();playback.last=time.monotonic()
        playback._remote_stop=Mock();playback._restore_route=Mock()
        # 10 periods divided into TTS-style 2048-byte chunks and a tail.
        raw=struct.pack('<3200h',*[(i%2000)-1000 for i in range(3200)])
        for offset in range(0,len(raw),2048):playback.buffer.put(raw[offset:offset+2048])
        blocks=[]
        def write(data):
            blocks.append(bytes(data))
            if len(blocks)==11:playback.event.set()
            return True
        playback._write=write;playback._run()
        expected=b''.join(raw[i:i+2]*2 for i in range(0,len(raw),2))
        self.assertEqual(expected,b''.join(blocks[1:]))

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

    def test_speaker_route_acquisition_and_ownership_aware_restore(self):
        playback=worker.PcmPlayback()
        with patch.object(worker,'adb') as adb, patch.object(playback,'_route',side_effect=['OFF','HP_NO_MIC','HP_NO_MIC']):
            playback._acquire_route()
            self.assertTrue(playback.restore_route)
            playback._restore_route()
            self.assertEqual([('shell','tinymix "Playback Path" "HP_NO_MIC"'),
                              ('shell','tinymix "Playback Path" "OFF"')], [c.args for c in adb.call_args_list])
        with patch.object(worker,'adb') as adb, patch.object(playback,'_route',side_effect=['HP_NO_MIC','HP_NO_MIC']):
            playback._acquire_route();playback._restore_route();adb.assert_not_called()
        with patch.object(worker,'adb') as adb, patch.object(playback,'_route',side_effect=['SPK','HP_NO_MIC','HP_NO_MIC']):
            playback._acquire_route();playback._restore_route()
            self.assertEqual([('shell','tinymix "Playback Path" "HP_NO_MIC"'),
                              ('shell','tinymix "Playback Path" "SPK"')],[c.args for c in adb.call_args_list])
        playback.restore_route=True
        with patch.object(worker,'adb') as adb,patch.object(playback,'_route',return_value='HP'):
            playback._restore_route();adb.assert_not_called()
            with patch.object(playback,'_route',return_value='BT'):
                with self.assertRaises(RuntimeError):playback._acquire_route()

    def test_speaker_failed_start_restores_route(self):
        playback=worker.PcmPlayback()
        with patch.object(worker,'ensure_adb_connection'),patch.object(playback,'_remote_stop'),patch.object(playback,'_acquire_route'), \
             patch.object(playback,'_restore_route') as restore, \
             patch.object(worker.subprocess,'Popen',side_effect=OSError('unavailable')):
            with self.assertRaises(OSError):playback.call('start',{'session':'a'*32})
            restore.assert_called_once()

    def test_speaker_info_reports_host_failure_instead_of_transport_success(self):
        from interaction import SpeakerPlugin
        card=SpeakerPlugin('test',None);card.session='current';card.frames=15
        with patch('interaction.android_call',return_value={'alive':False,'error':None}):
            out=card.dispatch('info',{})
        self.assertEqual('error',out['state'])
        self.assertIn('not_running',out['error'])

    def test_background_speaker_failure_status_contains_only_stable_error(self):
        import time
        playback=worker.PcmPlayback();playback.last=time.monotonic()
        playback._write=Mock(side_effect=OSError('private device path /secret/device'))
        playback._remote_stop=Mock();playback._restore_route=Mock()
        with patch('builtins.print'):
            playback._run()
        self.assertEqual('audio_io_failed',playback.call('status',{})['error'])

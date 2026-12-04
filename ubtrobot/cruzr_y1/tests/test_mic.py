"""Mic lifecycle, exact PCM format, framing and ownership without recording."""
import base64
import importlib.util
from pathlib import Path
import struct
import threading
import time
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch
from interaction import MicPlugin
from canvas_lifecycle import CanvasCard

spec = importlib.util.spec_from_file_location('mic_host_offline', Path(__file__).resolve().parents[1]/'deploy/android_worker.py')
host = importlib.util.module_from_spec(spec)
spec.loader.exec_module(host)


class MicTests(unittest.TestCase):
    def test_pull_discards_stale_frames_and_continues_with_fresh_audio(self):
        capture=host.PcmCapture();capture.session='a'*32
        stale={'stamp_ns':1,'received_monotonic_ns':time.monotonic_ns()-2_000_000_000,'sequence':1}
        fresh={'stamp_ns':2,'received_monotonic_ns':time.monotonic_ns(),'sequence':2,'pcm_b64':'AAAA'}
        capture.buffer.put(stale);capture.buffer.put(fresh)
        result=capture.call('pull',{'session':capture.session})
        self.assertEqual(2,result['sequence'])
        self.assertEqual(1,result['dropped'])
        self.assertIsNone(capture.error)
        self.assertFalse(capture.event.is_set())
        capture.buffer.put(stale)
        self.assertEqual('loading',capture.call('pull',{'session':capture.session})['state'])

    def test_stereo_downmix_is_signed_little_endian_without_clipping(self):
        stereo = struct.pack('<8h', 32767, 32767, -32768, -32768, -10, 10, 11, 12)
        self.assertEqual((32767, -32768, 0, 11), struct.unpack('<4h', host.PcmCapture.mono(stereo)))
        with self.assertRaises(ValueError): host.PcmCapture.mono(b'00')

    def test_fifo_wave_trailer_is_never_emitted_as_pcm(self):
        capture = host.PcmCapture()
        capture.last = time.monotonic()
        capture.process = Mock()
        capture.process.poll.return_value = 0
        capture._cleanup = Mock()
        stereo = struct.pack('<3200h', *([100, 200]*1600))
        trailer = b'RIFF'+bytes(40)
        with patch.object(host.select, 'select', return_value=([capture.process.stdout], [], [])), patch.object(host.os, 'read', side_effect=[stereo+trailer, b'']):
            capture._run()
        frame = capture.buffer.get_nowait()
        pcm = base64.b64decode(frame['pcm_b64'])
        self.assertEqual(struct.pack('<1600h', *([150]*1600)), pcm)
        self.assertTrue(capture.buffer.empty())
        self.assertIn('capture_ended', capture.error)
        capture._cleanup.assert_called_once()

    def test_mic_consumer_lease_stops_and_restores_capture(self):
        capture = host.PcmCapture()
        capture.last = time.monotonic()-3
        capture.process = Mock()
        capture.process.poll.return_value = 0
        capture._cleanup = Mock()
        capture._run()
        self.assertIn('lease_expired', capture.error)
        capture._cleanup.assert_called_once()
        with self.assertRaises(ValueError): capture.call('pull', {'session': 'other'})

    def test_route_restore_only_for_our_change_and_unchanged_route(self):
        capture = host.PcmCapture()
        with patch.object(host, 'adb') as adb, patch.object(capture, '_route', return_value='Main Mic'):
            capture._cleanup()
            self.assertEqual(1, adb.call_count)  # PID cleanup only
            capture.restore_route = True
            capture._cleanup()
            adb.assert_called_with('shell', 'tinymix "Capture MIC Path" "MIC OFF"')
        with patch.object(host, 'adb') as adb, patch.object(capture, '_route', return_value='Hands Free Mic'):
            capture._cleanup()
            self.assertEqual(1, adb.call_count)

    def test_canvas_boot_never_starts_mic(self):
        card = MicPlugin('test', None)
        with patch('interaction.android_call') as rpc:
            CanvasCard(card).start()
            self.assertEqual('idle', card.dispatch('info', {})['state'])
            rpc.assert_not_called()
        self.assertEqual([{'topic':'/test/mic/audio','format':'audio/pcm-16k',
                           'message_type':'audio_msgs/msg/AudioChunk'}], card.get_tool()['topic_out'])

    def test_card_publishes_exact_pcm_and_rejects_replayed_frame(self):
        card = MicPlugin('test', None)
        card.publisher = Mock()
        raw = struct.pack('<1600h', *([200]*1600))
        frame = {'state':'running','pcm_b64':base64.b64encode(raw).decode(),
                 'stamp_ns':123_000_000_004,'sequence':2,'dropped':1}
        def rpc(method, **args): return frame if method == 'mic.pull' else {}
        def message(): return Obj(header=Obj(stamp=Obj()))
        with patch('interaction.android_call', side_effect=rpc):
            card._run('session', threading.Event(), message)
        card.publisher.publish.assert_called_once()
        msg = card.publisher.publish.call_args.args[0]
        self.assertEqual(raw, msg.data)
        self.assertEqual('audio/pcm-16k', msg.format)
        self.assertEqual(123, msg.header.stamp.sec)
        self.assertEqual(4, msg.header.stamp.nanosec)
        self.assertEqual(200, card.peak)
        self.assertEqual(200, card.dc)
        self.assertEqual(0, card.ac_rms)
        self.assertEqual('near_silence',card.dispatch('info',{})['signal_state'])
        self.assertIn('replayed', card.error)

    def test_stop_after_host_restart_is_idle_but_cannot_stop_another_session(self):
        capture = host.PcmCapture()
        self.assertEqual('idle', capture.call('stop', {'session':'a'*32})['state'])
        capture.session = 'b'*32
        with self.assertRaises(ValueError): capture.call('stop', {'session':'a'*32})
        self.assertEqual('b'*32, capture.session)

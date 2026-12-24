"""Offline TRON2 USB audio contracts: fake ALSA endpoints, ROS and motion ownership."""
import asyncio
import io
import json
import os
import struct
import subprocess
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

import audio
import check
from device import Adapter
from test_sensors import settings


CARDS = ''' 0 [HDA            ]: tegra-hda - NVIDIA Jetson HDA
 1 [APE            ]: tegra-ape - NVIDIA Jetson APE
 2 [P10            ]: USB-Audio - Poly Sync 10
                      Plantronics Poly Sync 10 at usb-3610000.usb-2.1, full speed
 3 [Other          ]: USB-Audio - USB headset'''
LISTING = '''card 0: HDA [Jetson HDA], device 0: HDMI [HDMI]
card 1: APE [Jetson APE], device 0: APE [APE]
card 2: P10 [Poly Sync 10], device 0: USB Audio [USB Audio]
card 3: Other [USB headset], device 1: USB Audio [USB Audio]'''
DEVICE = 'plughw:CARD=P10,DEV=0'
RAW = ['-q', '-D', DEVICE, '-t', 'raw', '-f', 'S16_LE', '-r', '16000', '-c', '1']
FRAME = b'\x12\x34' * 512
TOPIC = '/perception/tts'


class Process:
    def __init__(self, capture=False):
        self.exit = None
        self.stderr = io.BytesIO()
        self.stdin = self.stdout = None
        if capture:
            r, w = os.pipe()
            self.stdout = os.fdopen(r, 'rb', buffering=0)
            self.usb = os.fdopen(w, 'wb', buffering=0)
        else:
            self.stdin = io.BytesIO()

    def poll(self):
        return self.exit

    def terminate(self):
        self.exit = -15
        if self.stdout:
            self.usb.close()

    def wait(self, timeout):
        return self.exit


class AudioTests(unittest.TestCase):
    def setUp(self):
        self.a = Adapter(lambda *_: None, settings(enabled_cards=['ext_mic', 'speaker', 'press']))
        self.mic, self.speaker = self.a.audio['ext_mic'], self.a.audio['speaker']
        self.bus = self.a.audio_bus
        self.bus.publisher, self.bus.subscribe = Mock(), Mock()
        self.call = self.a.call
        self.paths = self.enter_patch('audio.Path')
        self.cards = self.paths.return_value.read_text
        self.cards.return_value = CARDS
        self.run = self.enter_patch('audio.subprocess.run')
        self.run.return_value = subprocess.CompletedProcess([], 0, LISTING, '')
        self.popen = self.enter_patch('audio.subprocess.Popen')
        self.addCleanup(self.a.close_audio)

    def enter_patch(self, name):
        ctx = patch(name)
        self.addCleanup(ctx.stop)
        return ctx.start()

    def test_list_and_read_only_check_do_not_access_alsa_or_start_ros(self):
        def rpc(method, params):
            self.assertEqual((method, params['arguments']), ('tools/call', {'action': 'info'}))
            info = self.call(params['name'], params['arguments'])
            return {'content': [{'text': json.dumps(info)}]}

        seen = {}
        with patch.object(check, 'rpc', side_effect=rpc):
            for tool in self.a.tools():
                name = tool['name']
                if name in self.a.audio:
                    check.check_audio(tool)
                    seen[name] = tool['type']
                    self.assertNotIn('config', tool['inputSchema']['properties']['action']['enum'])
        self.assertEqual(seen, {'ext_mic': 'sensor', 'speaker': 'actuator'})
        self.assertIsNone(self.bus.node)
        self.cards.assert_not_called()
        self.run.assert_not_called()
        self.popen.assert_not_called()

    def masked_asound(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        # Resolve all discovery paths inside the fixture; /proc/asound/cards is absent.
        self.paths.side_effect = lambda path: root / path.lstrip('/')
        self.run.return_value.stdout = (LISTING.replace('0: HDA', '1: HDA').replace('1: APE', '2: APE')
                                       .replace('2: P10', '0: P10'))
        return root

    def test_masked_proc_usb_by_id(self):
        by_id = self.masked_asound() / 'dev/snd/by-id'
        by_id.mkdir(parents=True)
        (by_id.parent / 'controlC0').touch()
        (by_id / 'usb-Plantronics_Poly_Sync_10-00').symlink_to('../controlC0')
        self.assertEqual(audio.resolve_device('', True),
                         dict(index=0, card_id='P10', label='Poly Sync 10', device=DEVICE))

    def test_masked_proc_sysfs_usb_bus_and_subsystem_exclude_onboard_cards(self):
        root = self.masked_asound()
        sound = root / 'sys/class/sound'
        for index, path in enumerate(('3610000.usb/usb1/1-2/1-2:1.0', '3510000.hda', 'sound', 'other')):
            card = sound / f'card{index}'
            device = root / 'sys/devices/platform' / path
            card.mkdir(parents=True)
            device.mkdir(parents=True)
            (card / 'device').symlink_to(device)
        usb = root / 'sys/bus/usb'
        usb.mkdir(parents=True)
        (sound / 'card3/device/subsystem').symlink_to(usb)
        self.assertEqual(audio.resolve_device('', False)['device'], DEVICE)
        self.assertEqual(audio.resolve_device('plughw:Other,1', True)['index'], 3)
        for card in ('HDA', 'APE'):
            with self.assertRaisesRegex(ValueError, 'No USB'):
                audio.resolve_device(card, False)

    def test_usb_direction_card_id_and_index_must_all_match(self):
        self.run.return_value.stdout = LISTING.replace('2: P10', '2: Replaced')
        selected = audio.resolve_device('', True)
        self.assertEqual(selected, dict(index=3, card_id='Other', label='USB headset',
                                        device='plughw:CARD=Other,DEV=1'))
        self.assertEqual(self.run.call_args.args[0], ['arecord', '-l'])
        self.run.return_value.stdout = LISTING
        self.assertEqual(audio.resolve_device('P10', False)['device'], DEVICE)
        self.assertEqual(self.run.call_args.args[0], ['aplay', '-l'])
        self.assertEqual(audio.resolve_device('plughw:P10,0', True)['index'], 2)
        for device in ('APE', 'HDA', 'plughw:CARD=Other,DEV=0'):
            with self.assertRaisesRegex(ValueError, 'No USB'):
                audio.resolve_device(device, False)

    def test_missing_capture_and_hotplug_after_renumbering(self):
        self.cards.return_value = CARDS.split(' 2 [')[0]
        error = self.call('ext_mic', dict(action='start'))
        self.assertEqual(error['state'], 'error')
        self.assertIn('No USB audio capture device found', error['last_error'])
        self.assertEqual(self.call('ext_mic', {'action': 'info'}), dict(error, read_only=True))
        self.popen.assert_not_called()
        self.cards.return_value = CARDS.replace('2 [P10', '7 [P10')
        self.run.return_value.stdout = LISTING.replace('2: P10', '7: P10')
        self.popen.return_value = Process(capture=True)
        info = self.call('ext_mic', dict(action='start'))
        self.assertEqual((info['device'], info['index']), (DEVICE, 7))

    def test_config_metadata_and_unsafe_values(self):
        for name in self.a.audio:
            args = dict(action='config', device=DEVICE, instance_id='one', _trace_id='secret')
            result = self.call(name, args)
            self.assertEqual(result['config'], dict(device=DEVICE))
            self.assertNotIn('secret', str(result))
            for bad in ('2', 'plughw:2,0', 'default', 'pulse', 'plughw:default', 'P10;id', '--help', '../P10', 'P10\n',
                        DEVICE + ',foo', 'plughw:P10,$(id)', False, 0, ['P10']):
                self.assertEqual(self.call(name, dict(args, device=bad))['state'], 'error', bad)
            with self.assertRaisesRegex(ValueError, 'metadata'):
                self.call(name, dict(args, _trace_id='invalid\n'))
            self.assertEqual(self.call(name, dict(action='info'))['config']['device'], DEVICE)
            cleared = self.call(name, dict(action='config', device=None))
            self.assertEqual(cleared['config'], {'device': ''})
        self.run.assert_not_called()
        self.popen.assert_not_called()

    def test_mic_short_reads_publish_exact_frames_drain_overruns_and_unplug(self):
        p = self.popen.return_value = Process(capture=True)
        p.stderr = io.BytesIO(b'overrun!!!\n' * 8192 + b'USB disconnected\n')
        published = threading.Event()
        self.bus.publisher.return_value.side_effect = lambda frame: published.set()
        self.assertEqual(self.call('ext_mic', dict(action='start'))['state'], 'running')
        self.assertEqual(self.popen.call_args.args[0], ['arecord', *RAW, '--period-time=32000', '--buffer-time=256000'])
        self.assertFalse(self.popen.call_args.kwargs.get('shell'))
        stream = self.mic.stream
        p.usb.write(FRAME[:38])
        p.usb.write(FRAME[38:] + FRAME[:500])
        self.assertTrue(published.wait(2))
        stream.drain.join(2)
        self.assertTrue(stream.drain.daemon)
        self.assertEqual(self.mic.info()['overruns'], 8192)
        p.usb.close()
        stream.worker.join(2)
        self.bus.publisher.return_value.assert_called_once_with(FRAME)
        info = self.mic.info()
        self.assertEqual((info['state'], info['frames']), ('error', 1))
        self.assertIn('USB disconnected', info['last_error'])
        self.assertTrue(p.stdout.closed and p.stderr.closed)
        self.assertIsNotNone(p.poll())
        self.assertEqual(self.call('ext_mic', dict(action='stop'))['state'], 'idle')

    def test_stop_releases_a_blocked_microphone_and_allows_restart(self):
        for _ in range(2):
            p = self.popen.return_value = Process(capture=True)
            self.call('ext_mic', dict(action='start'))
            stream = self.mic.stream
            self.call('ext_mic', dict(action='stop'))
            self.assertFalse(stream.worker.is_alive())
            self.assertTrue(p.stdout.closed and p.stderr.closed)
        self.assertEqual(self.popen.call_count, 2)

    def test_stop_kills_and_reaps_an_unresponsive_process(self):
        p = self.popen.return_value = Process(capture=True)
        p.kill, p.terminate = Mock(side_effect=p.terminate), Mock()
        p.wait = Mock(side_effect=[subprocess.TimeoutExpired('arecord', 1), -9])
        self.call('ext_mic', dict(action='start'))
        self.assertEqual(self.call('ext_mic', dict(action='stop'))['state'], 'idle')
        p.kill.assert_called_once()
        self.assertEqual(p.wait.call_count, 2)
        self.assertTrue(p.stdout.closed and p.stderr.closed)

    def test_tts_prebuffer_preserves_start_and_partial_tail(self):
        q = audio.PlaybackBuffer(TOPIC)
        data = FRAME + bytes(94000) + b'\x01\x00'
        q.receive(audio.FORMAT, data[:574])
        q.receive('pcm_16k_16bit_mono', data[574:])
        self.assertEqual(q.dropped_bytes, 0)
        self.assertEqual(b''.join(q.take() for _ in range(93)), data)
        burst = bytes(100000) + FRAME
        q.receive(audio.FORMAT, burst)
        self.assertEqual(q.data, burst[-3000 * 32:])
        self.assertEqual(q.dropped_bytes, 5024)

    def test_live_discards_backlog_and_skips_pauses_only_with_audio_waiting(self):
        q = audio.PlaybackBuffer(audio.LIVE_TOPIC)
        q.receive(audio.FORMAT, FRAME * 2 + bytes(8 * 1024) + FRAME)
        self.assertEqual(len(q.data), 288 * 32)
        self.assertEqual(q.dropped_bytes, 2048)
        self.assertEqual(q.take(), FRAME)
        self.assertEqual(q.skipped_quiet, 8)
        q.receive(audio.FORMAT, bytes(1024))
        self.assertEqual(q.take(), bytes(1024))
        self.assertEqual(q.skipped_quiet, 8)

    def test_real_frames_use_backpressure_and_only_idle_silence_polls(self):
        stream = audio.Stream({}, TOPIC)
        stream.proc = Process()
        stream.proc.stdin.fileno = Mock(return_value=19)
        stream.buffer.receive(audio.FORMAT, FRAME * 3)
        stream.stop.wait = Mock(side_effect=lambda _: stream.stop.set())
        # Only after all speech: room for one silence frame, then two frames pending.
        pending = [struct.pack('i', n) for n in (2046, 2048)]
        with patch('audio.fcntl.ioctl', side_effect=pending) as ioctl:
            stream._play()
        self.assertEqual(stream.proc.stdin.getvalue(), FRAME * 3 + bytes(1024))
        self.assertEqual(ioctl.call_count, 2)
        stream.stop.wait.assert_called_once_with(0.008)

    def test_speaker_playout_and_stop(self):
        p = self.popen.return_value = Process()
        sent = threading.Event()
        p.stdin = Mock()
        p.stdin.fileno.return_value = -1  # No FIONREAD: fall back to paced idle silence.

        def write(frame):
            if frame == FRAME:
                sent.set()
            return len(frame)

        p.stdin.write.side_effect = write
        args = dict(action='start', input_topics=[TOPIC], input_bindings=[{'port': 0}])
        with patch('audio.fcntl.fcntl', side_effect=OSError) as shrink:
            started = self.call('speaker', args)
            shrink.assert_called_once()
        self.assertEqual((started['state'], started['queue_limit_ms']), ('ready', 3000))
        self.assertEqual(self.popen.call_args.args[0], ['aplay', *RAW, '--buffer-time=64000'])
        self.assertEqual(self.call('speaker', dict(args, input_topic=TOPIC))['state'], 'ready')
        info = self.call('speaker', dict(action='info'))
        self.assertEqual(info['topic_in'], [{'topic': TOPIC, 'format': audio.FORMAT}])
        self.popen.assert_called_once()
        topic, callback = self.bus.subscribe.call_args.args
        self.assertEqual(topic, TOPIC)
        callback('audio/mp3', FRAME)
        callback(audio.FORMAT, bytes(256 * 1024 + 2))
        callback(audio.FORMAT, b'x')
        self.assertEqual(self.speaker.info()['rejected'], 3)
        callback('pcm_16k_16bit_mono', FRAME)
        self.assertTrue(sent.wait(2))
        self.assertEqual(self.call('speaker', dict(action='stop'))['state'], 'idle')
        self.assertNotIn('topic_in', self.speaker.info())
        self.bus.subscribe.return_value.assert_called_once()
        p.stdin.close.assert_called_once()
        self.assertTrue(p.stderr.closed)
        self.assertIsNotNone(p.poll())

    def test_switching_topics_isolates_in_flight_callbacks(self):
        old, new = Process(), Process()
        self.popen.side_effect = [old, new]
        self.call('speaker', dict(action='start', input_topic=TOPIC))
        previous = self.bus.subscribe.call_args.args[1]
        result = self.call('speaker', dict(action='start', input_topic=audio.LIVE_TOPIC))
        self.assertTrue(old.stdin.closed)
        self.assertTrue(result['playing'] and result['live'])
        previous('invalid', FRAME)
        self.assertEqual(self.speaker.info()['rejected'], 0)
        self.assertEqual(self.call('speaker', dict(action='config', device='Other'))['state'], 'error')
        self.assertEqual(self.speaker.info()['device'], DEVICE)

    def test_broken_pipe_and_failed_subscription_both_release_aplay(self):
        args = dict(action='start', input_topic=audio.LIVE_TOPIC)
        p = self.popen.return_value = Process()
        p.stdin = Mock()
        p.stdin.write.side_effect = BrokenPipeError('USB removed')
        self.call('speaker', args)
        self.speaker.stream.worker.join(2)
        self.assertIn('USB removed', self.speaker.info()['last_error'])
        self.bus.subscribe.return_value.assert_called_once()
        p.stdin.close.assert_called_once()
        self.assertIsNotNone(p.poll())
        other = self.popen.return_value = Process()
        self.bus.subscribe.side_effect = RuntimeError('subscription failed')
        self.assertEqual(self.call('speaker', args)['state'], 'error')
        self.assertTrue(other.stdin.closed and other.stderr.closed)
        self.assertIsNotNone(other.poll())

    def test_bad_volume_or_missing_input_topic_opens_nothing(self):
        for value in (-1, 101, 10.5, True, None, "55"):
            self.assertEqual(self.call('speaker', dict(action='set_volume', volume=value))['state'], 'error')
        for topics in ([], [TOPIC, TOPIC], [audio.LIVE_TOPIC], TOPIC):
            args = dict(action='start', input_topic=TOPIC, input_topics=topics)
            self.assertEqual(self.call('speaker', args)['state'], 'error', topics)
        for topic in (None, '', '/bad name', '/mic//invalid', 1):
            self.assertEqual(self.call('speaker', dict(action='start', input_topic=topic))['state'], 'error')
        self.popen.assert_not_called()
        self.run.assert_not_called()

    def test_mixer_prefers_pcm_unmutes_and_reads_back_hardware_percent(self):
        level = 50
        writes = []

        def run(cmd, **kwargs):
            nonlocal level
            self.assertFalse(kwargs.get('shell'))
            if cmd == ['aplay', '-l']:
                data = LISTING
            else:
                self.assertEqual(cmd[:3], ['amixer', '-c', 'P10'])
                if cmd[3] == 'scontrols':
                    data = "Simple mixer control 'Master',0\nSimple mixer control 'PCM',0"
                elif cmd[3] == 'sget':
                    self.assertEqual(cmd[4], 'PCM,0')
                    data = f'Capabilities: pvolume pswitch\n  Front Left: Playback 20 [{level}%] [on]'
                else:
                    writes.append(cmd[3:])
                    level = int(cmd[5].strip('%'))
                    data = ''
            return subprocess.CompletedProcess(cmd, 0, data, '')

        self.run.side_effect = run
        self.assertEqual(self.call('speaker', dict(action='get_volume'))['volume'], 50)
        for volume in (70, 0):
            self.assertEqual(self.call('speaker', dict(action='set_volume', volume=volume))['volume'], volume)
        self.assertEqual(writes, [['sset', 'PCM,0', '70%', 'unmute'], ['sset', 'PCM,0', '0%']])
        self.popen.assert_not_called()

    def test_capture_only_mixer_is_not_a_playback_control(self):
        self.run.side_effect = [subprocess.CompletedProcess([], 0, data) for data in
                                (LISTING, "Simple mixer control 'Mic',0", 'Capabilities: cvolume cswitch')]
        result = self.call('speaker', dict(action='set_volume', volume=55))
        self.assertEqual(result['state'], 'error')
        self.assertIn('pvolume', result['last_error'])
        self.assertEqual(self.run.call_count, 3)

    def test_simultaneous_audio_with_press_active_and_shutdown(self):
        async def exercise():
            mic, out = Process(capture=True), Process()
            loop_thread = threading.get_ident()

            def spawn(cmd, **kwargs):
                self.assertNotEqual(threading.get_ident(), loop_thread)
                return mic if cmd[0] == 'arecord' else out

            self.popen.side_effect = spawn
            a = self.a
            with patch.object(a.press, 'active', dict(state='moving')) as active:
                capture, speaker = await asyncio.gather(
                    a.execute_tool('ext_mic', dict(action='start', instance_id='a')),
                    a.execute_tool('speaker', dict(action='start', input_topic=audio.LIVE_TOPIC)))
                self.assertTrue(capture['active'] and speaker['playing'])
                self.assertEqual(speaker['queue_limit_ms'], 288)
                self.assertIs(a.press.active, active)
                self.assertEqual(a._admissions, 0)
            with patch.object(a, '_pick_acp_ready', return_value=True):
                self.assertIsNone(a.pick_busy_reason(a.press))
            await asyncio.to_thread(a.close_audio)
            self.assertTrue(mic.stdout.closed and out.stdin.closed)
            self.assertEqual((await a.execute_tool('ext_mic', dict(action='start')))['state'], 'error')

        asyncio.run(exercise())


class RosTests(unittest.TestCase):
    def test_isolated_node_qos_reused_publisher_and_callback(self):
        rclpy, executors, qos = MagicMock(), MagicMock(), MagicMock()
        msg = SimpleNamespace(header=SimpleNamespace())
        kind = Mock(return_value=msg)
        modules = {'rclpy': rclpy, 'rclpy.executors': executors, 'rclpy.qos': qos,
                   'audio_msgs.msg': SimpleNamespace(AudioChunk=kind)}
        with patch.dict(sys.modules, modules):
            bus = audio.RosAudio()
            publish = bus.publisher()
            self.addCleanup(bus.close)
            node = rclpy.create_node.return_value
            executor = executors.SingleThreadedExecutor.return_value
            callback = Mock()
            unsubscribe = bus.subscribe(TOPIC, callback)
            rclpy.create_node.assert_called_once_with('limx_tron2_audio')
            executor.add_node.assert_called_once_with(node)
            qos.QoSProfile.assert_called_once_with(depth=10, reliability=qos.ReliabilityPolicy.BEST_EFFORT,
                                                   history=qos.HistoryPolicy.KEEP_LAST,
                                                   durability=qos.DurabilityPolicy.VOLATILE)
            publish(FRAME)
            bus.publisher()
            node.create_publisher.assert_called_once_with(kind, audio.MIC_TOPIC, bus.qos)
            node.create_publisher.return_value.publish.assert_called_once_with(msg)
            self.assertEqual((msg.format, msg.data), (audio.FORMAT, FRAME))
            self.assertIs(msg.header.stamp, node.get_clock().now().to_msg())
            node.create_subscription.call_args.args[2](msg)
            callback.assert_called_once_with(audio.FORMAT, FRAME)
            unsubscribe()
            node.destroy_subscription.assert_called_once_with(node.create_subscription.return_value)
            bus.close()
            executor.spin.assert_called_once()
            executor.shutdown.assert_called_once()
            node.destroy_node.assert_called_once()

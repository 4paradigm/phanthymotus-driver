"""Standard AudioChunk PCM-16k speaker via the Jetson host ADB bridge."""
import base64
import json
import os
import stat
from pathlib import Path
import queue
import re
import threading
import time
from urllib.request import Request, urlopen
from uuid import uuid4
from common.vendor_runtime import tool, action_schema

EOF = b'\x01\x00\xff\xff\x01\x00\xff\xff'


def android_call(method, **params):
    path = Path(os.environ.get('CRUZR_Y1_AUDIO_TOKEN_FILE', '/opt/phanthy-motus/data/cruzr_y1/audio.token'))
    info = path.stat()
    if not stat.S_ISREG(info.st_mode) or info.st_mode & 0o077:
        raise RuntimeError('audio_token_requires_mode_0600')
    token = path.read_text().strip()
    if not re.fullmatch('[a-f0-9]{64}',token):
        raise RuntimeError('invalid_audio_token_file')
    ident = uuid4().hex
    request = Request('http://127.0.0.1:18750/rpc', data=json.dumps({
        'jsonrpc':'2.0','id':ident,'method':method,'params':params}).encode(),
        headers={'Content-Type':'application/json','Authorization':'Bearer '+token})
    with urlopen(request, timeout=12) as response:
        result = json.loads(response.read(2*1024*1024))
    if not isinstance(result,dict) or result.get('jsonrpc') != '2.0' or result.get('id') != ident:
        raise RuntimeError('audio_rpc_response_id_mismatch')
    if 'error' in result:
        raise RuntimeError(result['error'])
    if not isinstance(result.get('result'),dict):
        raise RuntimeError('invalid_audio_rpc_result')
    return result['result']


class SpeakerPlugin:
    def __init__(self, namespace, ros2):
        self.namespace, self.ros2 = namespace, ros2
        self.lock = threading.RLock()
        self.input_lock = threading.Lock()
        self.node = self.sub = self.thread = self.session = None
        self.topic = None
        self.event = threading.Event()
        self.buffer = queue.Queue(maxsize=30)
        self.error = None
        self.frames = 0
        self.rpc_ms = 0.0

    def get_tool(self):
        schema = action_schema({'start': (['input_topic'], '订阅连接的单声道 PCM S16LE/16kHz AudioChunk。'),
                                'stop': ([], '停止本卡播放并释放订阅。'),
                                'info': ([], '读取播放流状态。'), 'get_volume': ([], '读取交互板扬声器音量。'), 'set_volume': (['volume'], '设置交互板扬声器音量，0–100。')},
                               {'input_topic': {'type':'string','description':'绝对 ROS topic，以 / 开头，仅含字母、数字、下划线和单斜杠；接收单声道 S16LE/16000Hz 的 audio_msgs/AudioChunk。'}, 'volume': {'type':'number','minimum':0,'maximum':100,'description':'扬声器音量，0–100。'}})
        schema['x-resource'] = 'mouth'
        return tool('speaker', 'actuator', '交互板扬声器；接收 audio/pcm-16k，支持 PCM 软件音量（不改变系统音量）。', schema,
                    topic_in=[{'format': 'audio/pcm-16k', 'message_type': 'audio_msgs/msg/AudioChunk'}])

    def start(self):
        return {'state': 'idle'}

    def _chunk(self, message, session):
        # Status RPCs/lifecycle calls can hold self.lock for seconds. They must
        # never silently discard live PCM callbacks while waiting on the host.
        with self.input_lock:
            if self.session != session or self.event.is_set():
                return
            raw = bytes(message.data)
            if raw == EOF:
                return  # Core/TTS terminator is not audible PCM
            if message.format not in ('audio/pcm-16k', 'pcm_16k_16bit_mono') or len(raw) % 2 or len(raw) > 32000:
                self.error = 'expected mono PCM S16LE/16kHz, maximum one second per chunk'
                self.event.set()
                return
            try:
                for offset in range(0, len(raw), 3200):
                    self.buffer.put_nowait(raw[offset:offset+3200])
            except queue.Full:
                self.error = 'speaker_input_exceeds_three_second_buffer'
                self.event.set()

    def _run(self, session, event):
        sequence, deadline = 0, time.monotonic()
        try:
            while not event.is_set():
                try: raw = self.buffer.get(timeout=.1)
                except queue.Empty:
                    raw = b''  # renew host lease while waiting for TTS
                    deadline = time.monotonic()
                if event.is_set():
                    break
                started = time.monotonic()
                android_call('speaker.push', session=session, sequence=sequence,
                             pcm_b64=base64.b64encode(raw).decode())
                self.rpc_ms = (time.monotonic()-started)*1000
                sequence += 1
                self.frames += bool(raw)
                deadline += len(raw)/32000
                if deadline < time.monotonic()-.1:
                    deadline=time.monotonic()
                event.wait(max(0, deadline-time.monotonic()-.04))
        except Exception as exc:
            self.error = type(exc).__name__+': '+str(exc)[:160]
            event.set()
        finally:
            try: android_call('speaker.stop', session=session)
            except Exception as exc:
                self.error = self.error or 'speaker_stop_unconfirmed: '+str(exc)[:160]

    def stop(self):
        with self.lock:
            self.event.set()
            if self.sub is not None:
                self.node.destroy_subscription(self.sub)
                self.sub = None
            # Stop remote output before waiting for an in-flight HTTP request.
            if self.session:
                android_call('speaker.stop', session=self.session)
            if self.thread:
                self.thread.join(timeout=13)
                if self.thread.is_alive():
                    raise RuntimeError('speaker_writer_stop_unconfirmed')
            self.thread = self.session = self.topic = None
            self.buffer = queue.Queue(maxsize=30)
            return {'state': 'idle'}

    def dispatch(self, action, args):
        try:
            if action in ('get_volume', 'set_volume'):
                params = {}
                if action == 'set_volume':
                    value = args.get('volume')
                    if isinstance(value, bool) or not isinstance(value, (int, float)) or not 0 <= value <= 100:
                        raise ValueError('speaker_volume_must_be_0_to_100')
                    params['volume'] = value
                return {'state': 'ready', **android_call('speaker.'+action, **params)}
            # The hardware status RPC must not hold the lock stop needs.
            if action == 'info':
                with self.lock:
                    session, error, topic = self.session, self.error, self.topic
                    frames, rpc_ms, queued = self.frames, self.rpc_ms, self.buffer.qsize()
                hardware = android_call('speaker.status') if session else {}
                problem = error or hardware.get('error')
                if session and hardware.get('alive') is not True:
                    problem = problem or 'speaker_process_not_running'
                return {'state': 'error' if problem else 'ready' if session else 'idle',
                        'input_topic': topic, 'error': problem, 'frames_sent': frames, 'hardware':hardware,
                        'queued_chunks': queued, 'push_rpc_ms': rpc_ms,
                        'format': 'audio/pcm-16k'}
            with self.lock:
                if action == 'stop':
                    return self.stop()
                if action != 'start':
                    raise ValueError('unknown_speaker_action')
                topic = args.get('input_topic')
                if not isinstance(topic, str) or not re.fullmatch(r'/[A-Za-z_][A-Za-z0-9_/]*', topic) or '//' in topic:
                    raise ValueError('start_requires_absolute_AudioChunk_input_topic')
                if topic == self.topic and self.session and not self.event.is_set():
                    return {'state': 'ready', 'input_topic': topic}
                self.stop()
                from audio_msgs.msg import AudioChunk
                from rclpy.node import Node
                from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
                if self.node is None:
                    self.node = Node('cruzr_y1_speaker', namespace=self.namespace, context=self.ros2.ctx_core)
                    self.ros2.executor_core.add_node(self.node)
                session = uuid4().hex
                self.session, self.topic = session, topic
                android_call('speaker.start', session=session)
                self.error = None
                self.frames = 0
                self.event = threading.Event()
                self.sub = self.node.create_subscription(AudioChunk, topic,
                    lambda msg, token=session: self._chunk(msg, token), QoSProfile(depth=3,
                        reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE))
                self.thread = threading.Thread(target=self._run, args=(session, self.event), daemon=True)
                self.thread.start()
                return {'state': 'ready', 'input_topic': topic}
        except Exception as exc:
            if action in ('get_volume', 'set_volume'):
                return {'state': 'error', 'error': type(exc).__name__+': '+str(exc)[:160]}
            self.error = type(exc).__name__+': '+str(exc)[:160]
            if action == 'start':
                try: self.stop()
                except Exception: pass
            return {'state': 'error', 'error': self.error}


class ExtMicPlugin:
    def __init__(self, namespace, ros2):
        self.namespace, self.ros2 = namespace, ros2
        self.topic = f'/{namespace}/ext_mic/audio'
        self.lock = threading.RLock()
        self.node = self.publisher = self.thread = self.session = None
        self.event = threading.Event()
        self.error = None
        self.chunks = self.dropped = self.peak = 0
        self.rms = self.ac_rms = self.dc = 0.0
        self.received_at = None

    def get_tool(self):
        return tool('ext_mic', 'sensor', 'External USB microphone on the interaction board; mono PCM S16LE/16kHz.',
                    action_schema({'start': ([], '开启麦克风采集。'), 'stop': ([], 'Stop USB capture; leave system mixer routes unchanged.'),
                                   'info': ([], '读取帧数、峰值、RMS 与采集状态。')}, {}),
                    topic_out=[{'topic': self.topic, 'format': 'audio/pcm-16k',
                                'message_type': 'audio_msgs/msg/AudioChunk'}])

    def start(self):
        return {'state': 'idle'}

    def stop(self):
        with self.lock:
            self.event.set()
            if self.session:
                android_call('ext_mic.stop', session=self.session)
            if self.thread:
                self.thread.join(timeout=13)
                if self.thread.is_alive():
                    raise RuntimeError('mic_reader_stop_unconfirmed')
            self.session = self.thread = None
            return {'state': 'idle'}

    def dispatch(self, action, args):
        try:
            with self.lock:
                if action == 'info':
                    age = None if self.received_at is None else time.monotonic()-self.received_at
                    state = 'idle' if not self.session else 'error' if self.error else 'loading' if age is None else 'stale' if age > 1.5 else 'running'
                    return {'state': state, 'error': self.error, 'chunks': self.chunks, 'dropped': self.dropped,
                            'peak': self.peak, 'rms': self.rms, 'ac_rms':self.ac_rms,'dc':self.dc,
                            'signal_state':'unmeasured' if age is None else 'near_silence' if self.ac_rms < 65 else 'signal_present',
                            'signal_note':'PCM amplitude only; signal_present does not prove speech or a working physical microphone',
                            'age_s': age, 'acoustically_verified': False,
                            'timestamp_basis': 'jetson_read_completion; hardware_clock_unverified',
                            'topic_out': self.get_tool()['topic_out']}
                if action == 'stop':
                    return self.stop()
                if action != 'start':
                    raise ValueError('unknown_mic_action')
                if self.session and not self.event.is_set():
                    return {'state': 'running', 'topic_out': self.get_tool()['topic_out']}
                self.stop()
                from audio_msgs.msg import AudioChunk
                from rclpy.node import Node
                from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
                if self.node is None:
                    self.node = Node('cruzr_y1_ext_mic', namespace=self.namespace, context=self.ros2.ctx_core)
                    self.ros2.executor_core.add_node(self.node)
                    self.publisher = self.node.create_publisher(AudioChunk, self.topic, QoSProfile(depth=5,
                        reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE))
                self.session = uuid4().hex
                android_call('ext_mic.start', session=self.session)
                self.event = threading.Event()
                self.error = None
                self.received_at = None
                self.chunks = self.dropped = self.peak = 0
                self.rms = self.ac_rms = self.dc = 0.0
                self.thread = threading.Thread(target=self._run, args=(self.session,self.event,AudioChunk), daemon=True)
                self.thread.start()
                return {'state': 'running', 'topic_out': self.get_tool()['topic_out']}
        except Exception as exc:
            self.error = type(exc).__name__+': '+str(exc)[:160]
            if action == 'start':
                try: self.stop()
                except Exception: pass
            return {'state': 'error', 'error': self.error}

    def _run(self, session, event, message_type):
        import math
        import struct
        previous = -1
        try:
            while not event.is_set():
                response = android_call('ext_mic.pull_batch', session=session)
                if event.is_set():
                    break
                if response.get('state') == 'loading':
                    continue
                for frame in response['frames']:
                    sequence = frame.get('sequence')
                    raw = base64.b64decode(frame['pcm_b64'], validate=True)
                    if type(sequence) is not int or sequence <= previous or len(raw) != 1024:
                        raise ValueError('invalid_or_replayed_mic_frame')
                    previous = sequence
                    values = struct.unpack('<512h', raw)
                    message = message_type()
                    message.header.stamp.sec, message.header.stamp.nanosec = divmod(frame['stamp_ns'], 1_000_000_000)
                    message.header.frame_id = 'external_usb_mic'
                    message.format, message.data = 'audio/pcm-16k', raw
                    # stop joins this thread; no publication can occur after stop returns.
                    if event.is_set():
                        break
                    self.publisher.publish(message)
                    self.chunks += 1
                    self.dropped = response.get('dropped', 0)
                    self.peak, self.rms = max(map(abs, values)), math.sqrt(sum(v*v for v in values)/len(values))
                    self.dc = sum(values)/len(values)
                    self.ac_rms = math.sqrt(sum((v-self.dc)**2 for v in values)/len(values))
                    self.received_at = time.monotonic()
        except Exception as exc:
            if not event.is_set():
                self.error = type(exc).__name__+': '+str(exc)[:160]
            event.set()
        finally:
            try: android_call('ext_mic.stop', session=session)
            except Exception as exc:
                self.error = self.error or 'mic_stop_unconfirmed: '+str(exc)[:120]

"""Standard AudioChunk PCM-16k speaker via the Jetson host ADB bridge."""
import base64
import json
import queue
import re
import threading
import time
from urllib.request import Request, urlopen
from uuid import uuid4
from common.vendor_runtime import tool, action_schema

EOF = b'\x01\x00\xff\xff\x01\x00\xff\xff'


def android_call(method, **params):
    request = Request('http://127.0.0.1:18750/rpc', data=json.dumps({'method': method, 'params': params}).encode(),
                      headers={'Content-Type': 'application/json'})
    with urlopen(request, timeout=12) as response:
        result = json.loads(response.read(2*1024*1024))
    if 'error' in result:
        raise RuntimeError(result['error'])
    return result['result']


class SpeakerPlugin:
    def __init__(self, namespace, ros2):
        self.namespace, self.ros2 = namespace, ros2
        self.lock = threading.RLock()
        self.node = self.sub = self.thread = self.session = None
        self.topic = None
        self.event = threading.Event()
        self.buffer = queue.Queue(maxsize=30)
        self.error = None
        self.frames = 0

    def get_tool(self):
        schema = action_schema({'start': (['input_topic'], '订阅连接的单声道 PCM S16LE/16kHz AudioChunk。'),
                                'stop': ([], '停止本卡播放并释放订阅。'),
                                'info': ([], '读取播放流状态。')},
                               {'input_topic': {'type': 'string'}})
        schema['x-resource'] = 'mouth'
        return tool('speaker', 'actuator', '交互板扬声器；接收 audio/pcm-16k，保留原厂系统音量。', schema,
                    topic_in=[{'format': 'audio/pcm-16k', 'message_type': 'audio_msgs/msg/AudioChunk'}])

    def start(self):
        return {'state': 'idle'}

    def _chunk(self, message, session):
        if not self.lock.acquire(blocking=False): return
        try:
            if self.session != session or self.event.is_set(): return
            raw = bytes(message.data)
            if raw == EOF: return  # Core/TTS terminator is not audible PCM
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
        finally:
            self.lock.release()

    def _run(self, session, event):
        sequence, deadline = 0, time.monotonic()
        try:
            while not event.is_set():
                try: raw = self.buffer.get(timeout=.1)
                except queue.Empty: raw = b''  # renew host lease while waiting for TTS
                if event.is_set(): break
                android_call('speaker.push', session=session, sequence=sequence,
                             pcm_b64=base64.b64encode(raw).decode())
                sequence += 1
                self.frames += bool(raw)
                deadline = max(deadline, time.monotonic())+len(raw)/32000
                event.wait(max(0, deadline-time.monotonic()))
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
            with self.lock:
                if action == 'info':
                    return {'state': 'error' if self.error else 'ready' if self.session else 'idle',
                            'input_topic': self.topic, 'error': self.error, 'frames_sent': self.frames,
                            'format': 'audio/pcm-16k'}
                if action == 'stop': return self.stop()
                if action != 'start': raise ValueError('unknown_speaker_action')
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
                self.error, self.frames, self.event = None, 0, threading.Event()
                self.sub = self.node.create_subscription(AudioChunk, topic,
                    lambda msg, token=session: self._chunk(msg, token), QoSProfile(depth=10,
                        reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE))
                self.thread = threading.Thread(target=self._run, args=(session, self.event), daemon=True)
                self.thread.start()
                return {'state': 'ready', 'input_topic': topic}
        except Exception as exc:
            self.error = type(exc).__name__+': '+str(exc)[:160]
            if action == 'start':
                try: self.stop()
                except Exception: pass
            return {'state': 'error', 'error': self.error}

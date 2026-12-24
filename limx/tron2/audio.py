"""USB-only ALSA streams for TRON2. Importing this module opens neither ALSA nor ROS."""
import fcntl
import os
import re
import struct
import subprocess
import termios
import threading
from contextlib import suppress
from pathlib import Path


FORMAT = 'audio/pcm-16k'
MIC_TOPIC = '/limx_tron2/ext_mic/audio'
LIVE_TOPIC = '/remote_control/mic'
FRAME_BYTES = 512 * 2  # 32 ms, mono S16_LE at 16 kHz
BYTES_PER_MS = 32
MAX_CHUNK = 256 * 1024
CARD_ID = r'[A-Za-z0-9_][A-Za-z0-9_-]{0,30}'
DEVICE = re.compile(rf'plughw:(?:CARD=)?({CARD_ID})(?:,(?:DEV=)?([0-9]{{1,3}}))?')


def device_selector(value):
    if value == '':
        return None, None
    if isinstance(value, str):
        match = DEVICE.fullmatch(value)
        card = match[1] if match else value
        if (re.fullmatch(CARD_ID, card) and not card.isdigit()
                and card not in ('default', 'sysdefault', 'hw', 'plughw', 'null', 'pulse')):
            return card, int(match[2] or 0) if match else 0
    raise ValueError('Expected a USB card ID (e.g. P10), plughw:CARD=P10,DEV=0 or empty for auto')


def _run(*args):
    result = subprocess.run(list(args), capture_output=True, text=True, errors='replace', timeout=3,
                            env={**os.environ, 'LC_ALL': 'C'})
    if result.returncode:
        raise RuntimeError(result.stderr.strip()[:240] or f'{args[0]} failed')
    return result.stdout


def _usb_cards():
    """Map USB indices to optional (card ID, label). Docker may mask /proc/asound."""
    usb = {}
    for link in Path('/dev/snd/by-id').glob('usb-*'):
        with suppress(OSError):
            m = re.fullmatch(r'controlC(\d+)', link.resolve(strict=True).name)
            if m:
                usb[int(m[1])] = (None, '')
    for card in Path('/sys/class/sound').glob('card[0-9]*'):
        index = card.name[4:]
        device = card / 'device'
        with suppress(OSError):
            if index.isdigit() and (re.search(r'/usb\d+/', str(device.resolve()))
                                    or (device / 'subsystem').resolve().name == 'usb'):
                usb[int(index)] = (None, '')
    # On bare metal retain the ID check against indices reused after hot-plug.
    with suppress(OSError):
        cards = Path('/proc/asound/cards').read_text(errors='replace')
        for line in cards.splitlines():
            m = re.match(rf'^\s*(\d+)\s+\[\s*({CARD_ID})\s*\]\s*:\s*USB-Audio\s*-\s*(.*)', line)
            if m:
                usb[int(m[1])] = (m[2], m[3].strip())
    return usb


def resolve_device(device, capture):
    """Intersect USB identities with the current direction-specific ALSA list on each start."""
    wanted, dev = device_selector(device)
    direction = 'capture' if capture else 'playback'
    missing = f'No USB audio {direction} device found' + (f' for {device}' if device else '')
    usb = _usb_cards()
    if not usb:
        raise ValueError(missing)
    try:
        listing = _run('arecord' if capture else 'aplay', '-l')
    except RuntimeError as exc:
        raise ValueError(f'{missing}: {exc}') from exc
    for line in listing.splitlines():
        m = re.match(rf'^card\s+(\d+):\s+({CARD_ID})\s+\[([^\]]*)\],\s+device\s+(\d+):', line.strip())
        if not m:
            continue
        index, card, number = int(m[1]), m[2], int(m[4])
        if index not in usb or card.isdigit() or wanted not in (None, card) or dev not in (None, number):
            continue
        proc_id, label = usb[index]
        if proc_id is not None and proc_id != card:
            continue
        return dict(card_id=card, label=label or m[3].strip(), index=index,
                    device=f'plughw:CARD={card},DEV={number}')
    raise ValueError(missing)


def mixer_volume(card, volume=None):
    cmd = ('amixer', '-c', card)
    controls = re.findall(r"Simple mixer control '([^']+)',(\d+)", _run(*cmd, 'scontrols'))
    preferred = ('PCM', 'Speaker', 'Master', 'Headphone')
    controls.sort(key=lambda c: preferred.index(c[0]) if c[0] in preferred else len(preferred))
    for name, index in controls:
        control = f'{name},{index}'
        info = _run(*cmd, 'sget', control)
        if not re.search(r'\bpvolume\b', info):
            continue
        if volume is not None:
            unmute = ['unmute'] if volume > 0 and 'pswitch' in info else []
            _run(*cmd, 'sset', control, f'{volume}%', *unmute)
            info = _run(*cmd, 'sget', control)
        level = re.search(r'Playback \d+ \[(\d+)%\]', info)
        if level:
            return dict(control=control, volume=int(level[1]))
        raise ValueError(f'{control} reports no playback percentage')
    raise ValueError(f'No playback mixer with pvolume on USB card {card}')


class RosAudio:
    """Share the driver’s default ROS context, never its camera/servo executor."""
    def __init__(self):
        self.lock = threading.Lock()
        self.node = self.pub = None

    def _ensure_node(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        with self.lock:
            if self.node is None:
                self.qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                      history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
                node = rclpy.create_node('limx_tron2_audio')
                try:
                    self.executor = SingleThreadedExecutor()
                    self.executor.add_node(node)
                    self.thread = threading.Thread(target=self.executor.spin, name='tron2-audio-ros', daemon=True)
                    self.thread.start()
                except Exception:
                    node.destroy_node()
                    raise
                self.node = node
            return self.node

    def publisher(self):
        from audio_msgs.msg import AudioChunk
        node = self._ensure_node()
        if self.pub is None:
            self.pub = node.create_publisher(AudioChunk, MIC_TOPIC, self.qos)

        def publish(frame):
            msg = AudioChunk()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.format, msg.data = FORMAT, frame
            self.pub.publish(msg)
        return publish

    def subscribe(self, topic, receive):
        from audio_msgs.msg import AudioChunk
        node = self._ensure_node()
        sub = node.create_subscription(AudioChunk, topic, lambda m: receive(m.format, m.data), self.qos)
        return lambda: node.destroy_subscription(sub)

    def close(self):
        if self.node is not None:
            try:
                self.executor.shutdown(timeout_sec=1.)
                self.thread.join(timeout=1.)
            finally:
                self.node.destroy_node()
                self.node = self.pub = None


class PlaybackBuffer:
    """Bound duration, not message count. The DDS callback never waits for aplay."""
    def __init__(self, topic):
        self.live = topic == LIVE_TOPIC
        self.limit_ms = 288 if self.live else 3000
        self.data = bytearray()
        self.lock = threading.Lock()
        self.dropped_bytes = self.skipped_quiet = self.rejected = 0
        self.last_error = None

    def receive(self, fmt, data):
        if fmt not in (FORMAT, 'pcm_16k_16bit_mono') or len(data) > MAX_CHUNK or len(data) % 2:
            self.rejected += 1
            self.last_error = 'Expected 16 kHz mono S16_LE, at most 256 KiB per message'
            return
        with self.lock:
            self.data.extend(data)
            excess = len(self.data) - self.limit_ms * BYTES_PER_MS
            if excess > 0:
                excess += excess % 2  # Drop the oldest complete S16_LE samples, never the tail.
                del self.data[:excess]
                self.dropped_bytes += excess

    def take(self):
        with self.lock:
            while self.data:
                frame = bytes(self.data[:FRAME_BYTES])
                del self.data[:FRAME_BYTES]
                if self.live and self.data:
                    samples = memoryview(frame).cast('h')  # Jetson is little-endian.
                    if max(max(samples), -min(samples)) < 800:
                        self.skipped_quiet += 1
                        continue
                return frame
        return None


def _pipe_bytes(pipe):
    try:
        data = fcntl.ioctl(pipe.fileno(), termios.FIONREAD, bytes(4))
        return struct.unpack('i', data)[0]
    except (AttributeError, OSError, TypeError, ValueError):
        return None


class Stream:
    """One ALSA process per start. A late ROS callback can only write to its old buffer."""
    def __init__(self, endpoint, topic):
        self.endpoint, self.topic = endpoint, topic
        self.buffer = PlaybackBuffer(topic) if topic else None
        self.stop = threading.Event()
        self.reap_lock = threading.Lock()
        self.proc = self.worker = self.drain = self.unsubscribe = None
        self.error = self.diagnostic = None
        self.frames = self.xruns = 0

    def start(self, bus):
        playback = self.buffer is not None
        cmd = ['aplay' if playback else 'arecord', '-q', '-D', self.endpoint['device'], '-t', 'raw',
               '-f', 'S16_LE', '-r', '16000', '-c', '1']
        cmd += ['--buffer-time=64000'] if playback else ['--period-time=32000', '--buffer-time=256000']
        if not playback:
            self.publish = bus.publisher()
        try:
            self.proc = subprocess.Popen(cmd, bufsize=0, stderr=subprocess.PIPE,
                                         stdin=subprocess.PIPE if playback else subprocess.DEVNULL,
                                         stdout=subprocess.DEVNULL if playback else subprocess.PIPE)
            self.drain = threading.Thread(target=self._stderr, name=cmd[0]+'-stderr', daemon=True)
            self.drain.start()
            if self.proc.poll() is not None:
                raise RuntimeError(cmd[0] + ' exited on startup')
            if playback:
                with suppress(AttributeError, OSError, TypeError, ValueError):
                    fcntl.fcntl(self.proc.stdin.fileno(), getattr(fcntl, 'F_SETPIPE_SZ', 1031), 4 * FRAME_BYTES)
                self.unsubscribe = bus.subscribe(self.topic, self.buffer.receive)
            self.worker = threading.Thread(target=self._run, name=cmd[0], daemon=True)
            self.worker.start()
        except Exception:
            self._release()
            raise

    def _stderr(self):
        # A full diagnostics pipe otherwise blocks arecord even with a healthy USB link.
        with suppress(OSError, ValueError):
            for line in iter(self.proc.stderr.readline, b''):
                self.diagnostic = line.decode(errors='replace').strip()[-200:]
                if b'overrun' in line or b'underrun' in line:
                    self.xruns += 1

    def _capture(self):
        frame = b''
        while not self.stop.is_set():
            chunk = self.proc.stdout.read(FRAME_BYTES - len(frame))
            if not chunk:
                raise EOFError('arecord ended; check USB capture device')
            frame += chunk
            if len(frame) == FRAME_BYTES and not self.stop.is_set():
                self.publish(frame)
                self.frames += 1
                frame = b''

    def _play(self):
        silence = bytes(FRAME_BYTES)
        while not self.stop.is_set():
            if self.proc.poll() is not None:
                raise BrokenPipeError('aplay exited; check USB playback device')
            frame = self.buffer.take()
            if frame is None:
                unread = _pipe_bytes(self.proc.stdin)
                if unread is None:
                    self.stop.wait(0.032)  # No pipe telemetry: pace only the idle filler.
                elif unread >= 2 * FRAME_BYTES:
                    self.stop.wait(0.008)
                    continue
                frame = silence
            else:
                self.frames += 1
            # Let aplay and its 4 KiB pipe pace speech against the hardware clock.
            pos = 0
            while pos < len(frame) and not self.stop.is_set():
                size = self.proc.stdin.write(frame[pos:])
                if not size:
                    raise BrokenPipeError('aplay stopped accepting data')
                pos += size

    def _run(self):
        try:
            if self.buffer:
                self._play()
            else:
                self._capture()
        except Exception as exc:
            if not self.stop.is_set():
                self.error = str(exc)[:240] or type(exc).__name__
        finally:
            self._release()

    def _terminate(self):
        with self.reap_lock:
            if self.proc and self.proc.poll() is None:
                with suppress(ProcessLookupError):
                    self.proc.terminate()
                try:
                    self.proc.wait(timeout=1.)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait(timeout=1.)

    def _release(self):
        if self.unsubscribe:
            with suppress(Exception):
                self.unsubscribe()
        self._terminate()
        if self.drain and self.drain.ident is not None:
            self.drain.join(timeout=1.)
        if self.proc:
            for pipe in (self.proc.stdin, self.proc.stdout, self.proc.stderr):
                if pipe is not None:
                    with suppress(OSError):
                        pipe.close()

    def close(self):
        self.stop.set()
        self._terminate()  # Unblock a pending read/write before joining the worker.
        self.worker.join(timeout=3.)
        if self.worker.is_alive():
            raise RuntimeError('Audio stream has not stopped')


class AudioCard:
    def __init__(self, name, bus):
        self.name, self.bus = name, bus
        self.capture = name == 'ext_mic'
        self.lock = threading.Lock()
        self.stream = self.last_error = None
        self.device = ''
        self.closed = False
        self.actions = {
            'start': ([] if self.capture else ['input_topic'], 'Start USB audio streaming.'),
            'stop': ([], 'Stop streaming and release the USB device.'),
            'info': ([], 'Read cached status without opening ALSA.')}
        if not self.capture:
            self.actions.update(set_volume=(['volume'], 'Set playback volume in percent.'),
                                get_volume=([], 'Read playback volume in percent.'))

    def tool(self, metadata):
        properties = dict(metadata)
        if not self.capture:
            properties.update(input_topic={'type': 'string', 'maxLength': 255},
                              volume={'type': 'integer', 'minimum': 0, 'maximum': 100})
        properties['action'] = {'type': 'string', 'enum': list(self.actions)}
        schema = {'type': 'object', 'additionalProperties': False, 'required': ['action'],
                  'properties': properties, 'x-action-params': {
                      a: dict(params=p, description=d) for a, (p, d) in self.actions.items()}}
        device = dict(type='string', scope='instance', title='USB ALSA device', default='',
                      description='Empty for auto, a USB card ID (P10), or plughw:CARD=P10,DEV=0.')
        config = dict(type='object', properties={'device': device}, additionalProperties=False)
        if self.capture:
            return dict(name=self.name, type='sensor', multiInstance=False, inputSchema=schema,
                        description='External USB microphone: 16 kHz mono S16_LE, 32 ms frames.',
                        configSchema=config, topic_out=[dict(topic=MIC_TOPIC, format=FORMAT)])
        schema['x-resource'] = 'mouth'
        return dict(name=self.name, type='actuator', multiInstance=False, inputSchema=schema,
                    description='USB speaker: play a connected 16 kHz mono PCM topic or adjust volume.',
                    configSchema=config, topic_in=[dict(format=FORMAT)])

    def info(self):
        s = self.stream
        running = s is not None and s.worker.is_alive() and not s.error
        error = s.error if s else self.last_error
        state = ('running' if self.capture else 'ready') if running else ('error' if error else 'idle')
        result = dict(state=state, motion_sent=False, active=running, config=dict(device=self.device),
                      frames=s.frames if s else 0, last_error=error, format=FORMAT)
        if s:
            result.update(s.endpoint)
            if error and s.diagnostic:
                result['last_error'] = f'{error}: {s.diagnostic}'
        if self.capture:
            result.update(topic_out=[dict(topic=MIC_TOPIC, format=FORMAT)], period_ms=32,
                          overruns=s.xruns if s else 0)
        else:
            result.update(playing=running, input_topic=s.topic if s else None)
            if running:
                result['topic_in'] = [{'topic': s.topic, 'format': FORMAT}]
            if s:
                q = s.buffer
                result.update(live=q.live, queue_ms=len(q.data)/BYTES_PER_MS, queue_limit_ms=q.limit_ms,
                              rejected=q.rejected, dropped_bytes=q.dropped_bytes, skipped_quiet=q.skipped_quiet,
                              underruns=s.xruns, last_error=result['last_error'] or q.last_error)
        return result

    def _stop(self):
        if self.stream:
            self.stream.close()
        self.stream = self.last_error = None

    def close(self):
        with self.lock:
            self.closed = True
            self._stop()

    def dispatch(self, args):
        with self.lock:
            try:
                return self._dispatch(args)
            except Exception as exc:
                message = str(exc)[:240] or type(exc).__name__
                if args.get('action') == 'start' and self.stream is None:
                    self.last_error = message
                return {**self.info(), 'state': 'error', 'last_error': message}

    def _dispatch(self, args):
        action = args.get('action', 'info')
        if action == 'config':
            fields = ('device',)
        elif isinstance(action, str) and action in self.actions:
            fields = self.actions[action][0]
            if action == 'start' and not self.capture:
                fields = [*fields, 'input_topics', 'input_bindings']
        else:
            raise ValueError('Unexpected audio action')
        if set(args) - {'action', *fields}:
            raise ValueError('Unexpected audio arguments')
        if action == 'info':
            return {**self.info(), 'read_only': True}
        if self.closed:
            raise ValueError('Audio card is closed')
        if action == 'stop':
            self._stop()
        elif action == 'config':
            device = args.get('device', self.device)
            if device is None:
                device = ''
            device_selector(device)
            if self.stream and self.stream.worker.is_alive() and device != self.device:
                raise ValueError('Stop audio before changing device')
            if device != self.device:
                self._stop()
                self.device = device
        elif action == 'start':
            topic = args.get('input_topic')
            if 'input_topics' in args:
                topics = args['input_topics']
                if not isinstance(topics, list) or len(topics) != 1:
                    raise ValueError('Expected exactly one speaker input topic')
                if topic is not None and topic != topics[0]:
                    raise ValueError('input_topic and input_topics must agree')
                topic = topics[0]
            if not self.capture and (not isinstance(topic, str) or len(topic) > 255 or
                    not re.fullmatch(r'/?[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*', topic)):
                raise ValueError('A valid input_topic is required')
            if self.stream and self.stream.topic == topic and self.info()['active']:
                return self.info()
            self._stop()
            stream = Stream(resolve_device(self.device, self.capture), topic)
            stream.start(self.bus)
            self.stream = stream
        else:
            volume = args.get('volume')
            if action == 'set_volume' and (type(volume) is not int or not 0 <= volume <= 100):
                raise ValueError('volume must be an integer from 0 to 100')
            active = self.info()['active']
            endpoint = self.stream.endpoint if active else resolve_device(self.device, False)
            return {**endpoint, **mixer_volume(endpoint['card_id'], volume),
                    'state': 'ready' if active else 'idle', 'motion_sent': False}
        return self.info()

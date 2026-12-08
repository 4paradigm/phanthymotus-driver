#!/usr/bin/env python3
"""Optional Jetson-host ADB bridge. Fixed methods, loopback only, no shell eval.

Run as the Jetson user whose ADB key the operator approved on the robot tablet.
Never stores SSH keys in the driver container. No playback/recording on startup.
"""
import base64
from array import array
import sys
import hmac
import stat
from pathlib import Path
import json
import os
import re
import subprocess
import threading
import queue
import select
import struct
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

SERIAL = os.environ.get('CRUZR_Y1_ANDROID_SERIAL', '192.168.1.111:5555')
ADB = os.environ.get('CRUZR_Y1_ADB', '/usr/bin/adb')



# Only these driver-owned identifiers may cross the host/container boundary.
# Vendor/subprocess exception text is never a public API response.
PUBLIC_ERRORS = frozenset({
    'adb_output_too_large', 'speaker_route_unknown', 'speaker_route_not_confirmed',
    'speaker_writer_stop_not_confirmed', 'invalid_speaker_session',
    'speaker_session_mismatch', 'speaker_process_exited', 'speaker_sequence_mismatch',
    'invalid_pcm16k_chunk', 'speaker_buffer_full', 'unsupported_speaker_action',
    'speaker_input_lease_expired', 'tablet_tinyplay_exited', 'speaker_stop_unconfirmed',
    'speaker_route_restore_failed', 'microphone_stop_unconfirmed',
    'invalid_mic_session', 'microphone_busy',
    'mic_session_mismatch', 'unknown_mic_action',
    'microphone_consumer_lease_expired', 'microphone_capture_ended',
    'microphone_cleanup_unconfirmed',
    'android_adb_unavailable', 'external_microphone_missing_or_ambiguous',
})


def public_error(exc):
    if isinstance(exc, subprocess.TimeoutExpired):
        return 'adb_timeout'
    if isinstance(exc, subprocess.CalledProcessError):
        return 'adb_command_failed'
    message = str(exc)
    if message in PUBLIC_ERRORS:
        return message
    if message.startswith('speaker_route_busy:'):
        return 'speaker_route_busy'
    if message.startswith('speaker_busy;'):
        return 'speaker_busy'
    if isinstance(exc, ValueError):
        return 'invalid_audio_argument'
    if isinstance(exc, TimeoutError):
        return 'audio_timeout'
    if isinstance(exc, OSError):
        return 'audio_io_failed'
    return 'audio_operation_failed'


def log_error(scope, exc, credential=None):
    # Detailed diagnostics stay in the host journal. Never print a subprocess
    # command/output: it can contain arbitrary request/device-derived fields.
    if isinstance(exc, subprocess.SubprocessError):
        detail = 'returncode='+str(getattr(exc,'returncode',None))+' timeout='+str(getattr(exc,'timeout',None))
    else:
        detail = str(exc)
    if credential:
        detail=detail.replace(credential,'[redacted]')
    escaped = detail.encode('unicode_escape',errors='backslashreplace').decode('ascii')[:200]
    print('[android-audio] '+scope+' code='+public_error(exc)+' type='+type(exc).__name__+' detail='+escaped,flush=True)


def adb(*args, timeout=5, binary=False, input_data=None):
    result = subprocess.run([ADB, '-s', SERIAL, *args], capture_output=True, timeout=timeout, check=True, input=input_data)
    if len(result.stdout) > 8*1024*1024:
        raise ValueError('adb_output_too_large')
    return result.stdout if binary else result.stdout.decode('utf-8', errors='replace').strip()


_connection_lock = threading.Lock()


def ensure_adb_connection():
    """Recover a boot-time network race before admitting a new audio session.

    Only connects the fixed, previously authorized device; never retries a
    playback/capture command or restarts another process's ADB server.
    """
    with _connection_lock:
        def ready():
            result = subprocess.run([ADB,'-s',SERIAL,'get-state'],capture_output=True,timeout=3)
            return result.returncode == 0 and result.stdout.strip() == b'device'
        try:
            if ready():
                return
            subprocess.run([ADB,'connect',SERIAL],capture_output=True,timeout=5)
            if ready():
                return
        except (OSError,subprocess.SubprocessError):
            pass
        raise RuntimeError('android_adb_unavailable')


def stop_owned_process(pid_path, stream_path):
    script = ('p=$(cat '+pid_path+' 2>/dev/null); '
              'case "$p" in ""|*[!0-9]*) exit 0;; esac; '
              'if grep -q '+stream_path+' /proc/$p/cmdline 2>/dev/null; then kill "$p"; fi')
    adb('shell', '-T', 'sh', '-s', input_data=script.encode('utf-8'))


def terminate_process(process):
    if process and process.poll() is None:
        process.terminate()
        try: process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=2)


class PcmPlayback:
    """Bounded PCM stream with sequence/session checks and a two-second lease."""
    PATH = '/data/local/tmp/phanthy-motus-speaker.stdin'
    PID = '/data/local/tmp/phanthy-motus-speaker.pid'

    def __init__(self):
        self.lock = threading.RLock()
        self.session = None
        self.process = self.thread = None
        self.event = threading.Event()
        self.buffer = queue.Queue(maxsize=30)  # three seconds at 100ms/chunk
        self.last = 0
        self.sequence = 0
        self.error = None
        self.bytes_written = 0
        self.audio_bytes_written = self.underrun_periods = 0
        self.volume = 100.0
        self.route_lock = threading.Lock()
        self.restore_route = False
        self.previous_route = None
        self.output_route = os.environ.get('CRUZR_Y1_PLAYBACK_ROUTE','HP_NO_MIC')
        if self.output_route not in ('SPK','HP','HP_NO_MIC','SPK_HP'):
            raise ValueError('invalid_playback_route')

    def _gain(self, raw):
        # Attenuation only: 100 is bit-exact unity and 0 is mute.
        volume = self.volume
        if volume == 100:
            return raw
        samples = array('h')
        samples.frombytes(raw)
        if sys.byteorder != 'little':
            samples.byteswap()
        samples = array('h', (int(value * volume / 100) for value in samples))
        if sys.byteorder != 'little':
            samples.byteswap()
        return samples.tobytes()

    def _route(self):
        raw = adb('shell', 'tinymix "Playback Path"')
        match = re.search(r'>([A-Z_]+)(?: |$)', raw)
        if not match:
            raise RuntimeError('speaker_route_unknown')
        return match[1]

    def _acquire_route(self):
        with self.route_lock:
            route = self._route()
            if route not in ('OFF','SPK','HP','HP_NO_MIC','SPK_HP'):
                raise RuntimeError('speaker_route_busy:' + route)
            self.previous_route = route
            self.restore_route = route != self.output_route
            if self.restore_route:
                adb('shell', 'tinymix "Playback Path" "'+self.output_route+'"')
            if self._route() != self.output_route:
                raise RuntimeError('speaker_route_not_confirmed')

    def _restore_route(self):
        with self.route_lock:
            if self.restore_route:
                if self._route() == self.output_route:
                    adb('shell', 'tinymix "Playback Path" "'+self.previous_route+'"')
                self.restore_route = False

    def _remote_stop(self):
        stop_owned_process(self.PID, self.PATH)

    def _stop(self):
        self.event.set()
        process, thread = self.process, self.thread
        self._remote_stop()
        terminate_process(process)
        if thread:
            thread.join(timeout=2)
        if thread and thread.is_alive():
            raise RuntimeError('speaker_writer_stop_not_confirmed')
        self._restore_route()
        if process and process.stdin:
            process.stdin.close()
        self.session = self.process = self.thread = None
        self.buffer = queue.Queue(maxsize=30)
        return {'state': 'idle'}

    def call(self, action, args):
        with self.lock:
            if action == 'start':
                session = args.get('session')
                if not isinstance(session, str) or not re.fullmatch('[a-f0-9]{32}', session):
                    raise ValueError('invalid_speaker_session')
                if self.session:
                    raise RuntimeError('speaker_busy; stop existing session first')
                ensure_adb_connection()
                self._remote_stop()
                # ADB stdin is a socket and cannot be fopen'd through /proc/fd.
                # Relay it into a FIFO; keep a PID only for our own tinyplay.
                script = ('rm -f '+self.PATH+'; mkfifo '+self.PATH+
                          '; tinyplay '+self.PATH+' -D 0 -d 0 -p 320 -n 3 & p=$!; echo $p > '+self.PID+
                          '; cat > '+self.PATH+'; wait $p; r=$?; rm -f '+self.PATH+'; exit $r')
                try:
                    self._acquire_route()
                    self.process = subprocess.Popen([ADB, '-s', SERIAL, 'shell', '-T', script],
                    stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, bufsize=0)
                except Exception:
                    self._restore_route()
                    raise
                os.set_blocking(self.process.stdin.fileno(), False)
                self.session, self.sequence, self.last = session, 0, time.monotonic()
                self.error, self.bytes_written = None, 0
                self.audio_bytes_written = self.underrun_periods = 0
                self.event = threading.Event()
                self.thread = threading.Thread(target=self._run, daemon=True)
                self.thread.start()
                return {'state': 'ready', 'session': session}
            if action in ('get_volume', 'set_volume'):
                if action == 'set_volume':
                    value = args.get('volume')
                    if isinstance(value, bool) or not isinstance(value, (int, float)) or not 0 <= value <= 100:
                        raise ValueError('speaker_volume_must_be_0_to_100')
                    self.volume = float(value)
                return {'volume': self.volume, 'control': 'pcm_software', 'unit': 'percent'}
            if action == 'status':
                return {'session': self.session, 'error': self.error, 'bytes_written': self.bytes_written,
                        'audio_bytes_written':self.audio_bytes_written,'underrun_periods':self.underrun_periods,
                        'queued_chunks':self.buffer.qsize(),
                        'alive': bool(self.process and self.process.poll() is None),
                        'playback_route':self.output_route if self.session else None,
                        'route_basis':'configured_and_verified_at_start'}
            if action == 'stop' and self.session is None and isinstance(args.get('session'), str) and re.fullmatch('[a-f0-9]{32}', args['session']):
                return {'state': 'idle'}
            if args.get('session') != self.session or self.session is None:
                raise ValueError('speaker_session_mismatch')
            if action == 'stop':
                return self._stop()
            if action == 'push':
                if self.error or self.process.poll() is not None:
                    raise RuntimeError(self.error or 'speaker_process_exited')
                if type(args.get('sequence')) is not int or args['sequence'] != self.sequence:
                    raise ValueError('speaker_sequence_mismatch')
                raw = base64.b64decode(args.get('pcm_b64', ''), validate=True)
                if len(raw) > 3200 or len(raw) % 2:
                    raise ValueError('invalid_pcm16k_chunk')
                if raw:
                    try: self.buffer.put_nowait(raw)
                    except queue.Full: raise RuntimeError('speaker_buffer_full')
                self.sequence += 1
                self.last = time.monotonic()
                return {'accepted': True}
            raise ValueError('unsupported_speaker_action')

    def _write(self, data):
        pending = memoryview(data)
        while pending:
            if self.event.is_set():
                return False
            if time.monotonic()-self.last > 2:
                raise TimeoutError('speaker_input_lease_expired')
            if self.process.poll() is not None:
                raise RuntimeError('tablet_tinyplay_exited')
            if select.select([], [self.process.stdin], [], .1)[1]:
                try: size = os.write(self.process.stdin.fileno(), pending)
                except BlockingIOError: continue
                pending = pending[size:]
        return True

    def _run(self):
        try:
            # The rk809 device requires stereo; duplicate mono samples without
            # changing the public PCM-16k contract or introducing resampling.
            # A bounded lifetime is enforced by the lease, not this large size.
            size = 0x7fff0000
            header = struct.pack('<4sI4s4sIHHIIHH4sI', b'RIFF', size+36, b'WAVE',
                                 b'fmt ', 16, 1, 2, 16000, 64000, 4, 16, b'data', size)
            if not self._write(header):
                return
            # Feed 20ms blocks continuously. HTTP/TTS arrives in 100ms chunks
            # with scheduler/network jitter; starving tinyplay between those
            # chunks causes ALSA underruns and audible clicks. Empty input is
            # digital silence, not EOF. Pace against an absolute clock so RPC
            # latency never accumulates in the audio cadence.
            pending = bytearray()
            deadline = time.monotonic()
            buffering = True
            buffer_started = None
            had_audio = False
            while not self.event.is_set():
                if time.monotonic()-self.last > 2:
                    raise TimeoutError('speaker_input_lease_expired')
                # AudioChunk size need not be a multiple of 20ms. Concatenate
                # across boundaries before padding, otherwise 2048-byte input
                # inserts 16ms silence every 64ms and breaks speech rhythm.
                while len(pending) < (2048 if buffering else 640):
                    try: pending.extend(self.buffer.get_nowait())
                    except queue.Empty: break
                if pending and buffer_started is None:
                    buffer_started=time.monotonic()
                # Absorb 64ms of network jitter before starting/resuming,
                # with a bounded 64ms wait for a short final phrase.
                if buffering and (len(pending)>=2048 or (buffer_started is not None and time.monotonic()-buffer_started>=.064)):
                    buffering=False
                if buffering:
                    raw=b''
                else:
                    raw = bytes(pending[:640])
                    del pending[:640]
                    self.audio_bytes_written += len(raw)
                    if raw:
                        had_audio=True
                    if len(raw)<640:
                        if had_audio:
                            self.underrun_periods += 1
                        buffering,buffer_started=True,None
                raw = self._gain(raw.ljust(640,b'\0'))
                stereo = bytearray(len(raw)*2)
                stereo[0::4] = stereo[2::4] = raw[0::2]
                stereo[1::4] = stereo[3::4] = raw[1::2]
                if not self._write(stereo):
                    break
                self.bytes_written += len(raw)
                deadline += .02
                now = time.monotonic()
                if deadline < now-.02:
                    deadline=now
                self.event.wait(max(0,deadline-now))
        except Exception as exc:
            log_error('speaker_writer',exc)
            self.error = public_error(exc)
            self.event.set()
        finally:
            try: self._remote_stop()
            except Exception as exc:
                log_error('speaker_stop',exc)
                self.error = self.error or 'speaker_stop_unconfirmed'
            if self.process and self.process.poll() is None:
                self.process.terminate()
            try: self._restore_route()
            except Exception as exc:
                log_error('speaker_route_restore',exc)
                self.error = self.error or 'speaker_route_restore_failed'


PCM = PcmPlayback()


class PcmCapture:
    """On-demand external USB capture; bounded PCM queue and consumer lease."""
    PATH = '/data/local/tmp/phanthy-usb-capture'
    PID = '/data/local/tmp/phanthy-motus-mic.pid'

    def __init__(self):
        self.lock = threading.RLock()
        self.session = None
        self.process = self.thread = None
        self.event = threading.Event()
        self.buffer = queue.Queue(maxsize=5)
        self.last = 0
        self.error = None
        self.sequence = self.dropped = 0

    def _device(self):
        cards = adb('shell', 'cat /proc/asound/cards')
        candidates = re.findall(r'^\s*(\d+)\s+\[[^\]]+\]\s*:\s*USB-Audio', cards, re.M)
        matches = []
        for card in candidates:
            if int(card) > 31:
                continue
            profile = adb('shell', 'cat /proc/asound/card'+card+'/stream0')
            capture = profile.split('Capture:',1)[-1] if 'Capture:' in profile else ''
            if all(re.search(pattern,capture,re.M) for pattern in
                   (r'Format: S24_3LE\s*$',r'Channels: 2\s*$',r'Rates: 48000\s*$')):
                matches.append(card)
        if len(matches) != 1:
            raise RuntimeError('external_microphone_missing_or_ambiguous')
        return matches[0]

    def _cleanup(self):
        stop_owned_process(self.PID, self.PATH)

    def _stop(self):
        self.event.set()
        self._cleanup()
        terminate_process(self.process)
        if self.thread:
            self.thread.join(timeout=7)
            if self.thread.is_alive():
                raise RuntimeError('microphone_stop_unconfirmed')
        if self.process and self.process.stdout:
            self.process.stdout.close()
        self.session = self.thread = self.process = None
        self.buffer = queue.Queue(maxsize=5)
        return {'state': 'idle'}

    def call(self, action, args):
        with self.lock:
            if action == 'start':
                session = args.get('session')
                if not isinstance(session, str) or not re.fullmatch('[a-f0-9]{32}', session):
                    raise ValueError('invalid_mic_session')
                if self.session:
                    raise RuntimeError('microphone_busy')
                ensure_adb_connection()
                card = self._device()
                self.session, self.last = session, time.monotonic()
                self.error = None
                self.sequence = 0
                self.dropped = 0
                self.event = threading.Event()
                try:
                    # The stock tinycap requests S24_LE (32-bit container),
                    # which the DJI packed-24 USB endpoint cannot accept.
                    helper = str(Path(__file__).with_name('usb_capture'))
                    adb('push', helper, '/data/local/tmp/phanthy-usb-capture', timeout=10)
                    adb('shell', 'chmod 700 /data/local/tmp/phanthy-usb-capture')
                    script = ('/data/local/tmp/phanthy-usb-capture '+card+
                              ' & p=$!; echo $p > '+self.PID+'; wait $p')
                    self.process = subprocess.Popen([ADB, '-s', SERIAL, 'exec-out', script],
                        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
                    self.thread = threading.Thread(target=self._run, daemon=True)
                    self.thread.start()
                except Exception:
                    self._stop()
                    raise
                return {'state': 'running', 'session': session, 'format': 'audio/pcm-16k'}
            if action == 'stop' and self.session is None and isinstance(args.get('session'), str) and re.fullmatch('[a-f0-9]{32}', args['session']):
                return {'state': 'idle'}
            if not self.session or args.get('session') != self.session:
                raise ValueError('mic_session_mismatch')
            if action == 'stop':
                return self._stop()
            if action not in ('pull', 'pull_batch'):
                raise ValueError('unknown_mic_action')
            self.last = time.monotonic()
            if self.error:
                raise RuntimeError(self.error)
            # Wait for only the first frame; drain already available frames
            # without adding a batching delay. Each keeps its capture timestamp.
            frames = []
            while True:
                try:
                    frame = self.buffer.get(timeout=0 if frames else .5)
                except queue.Empty:
                    if self.error:
                        raise RuntimeError(self.error)
                    break
                age = time.monotonic_ns()-frame['received_monotonic_ns'] if 'received_monotonic_ns' in frame else time.time_ns()-frame['stamp_ns']
                if age > 250_000_000:
                    self.dropped += 1
                    continue
                frames.append(frame)
                if action == 'pull' or len(frames) >= 5:
                    break
            if not frames:
                return {'state': 'loading'}
            result = {'state': 'running', 'dropped': self.dropped,
                      'timestamp_basis': 'jetson_read_completion; hardware_clock_unverified'}
            return {**result, **frames[0]} if action == 'pull' else {**result, 'frames': frames}

    def _run(self):
        pending = bytearray()
        try:
            while not self.event.is_set():
                if time.monotonic()-self.last > 2:
                    raise TimeoutError('microphone_consumer_lease_expired')
                if not select.select([self.process.stdout], [], [], .1)[0]:
                    continue
                raw = os.read(self.process.stdout.fileno(), 65536)
                if not raw:
                    raise RuntimeError('microphone_capture_ended')
                pending.extend(raw)
                # Helper emits raw 512-sample PCM blocks, no WAV header/tail.
                while len(pending) >= 1024:
                    mono = bytes(pending[:1024])
                    del pending[:1024]
                    frame = {'pcm_b64': base64.b64encode(mono).decode(), 'stamp_ns': time.time_ns(),
                             'received_monotonic_ns':time.monotonic_ns(),
                             'sequence': self.sequence}
                    self.sequence += 1
                    if self.buffer.full():
                        try:
                            self.buffer.get_nowait()
                            self.dropped += 1
                        except queue.Empty:
                            pass  # consumer drained it after the full check
                    self.buffer.put_nowait(frame)
        except Exception as exc:
            if not self.event.is_set():
                log_error('microphone_reader',exc)
                self.error = public_error(exc)
            self.event.set()
        finally:
            try: self._cleanup()
            except Exception as exc:
                log_error('microphone_cleanup',exc)
                self.error = self.error or 'microphone_cleanup_unconfirmed'
            if self.process and self.process.poll() is None:
                self.process.terminate()


EXT_MIC = PcmCapture()


def dispatch(method, args):
    if method.startswith('ext_mic.'):
        return EXT_MIC.call(method.removeprefix('ext_mic.'), args)
    if method.startswith('speaker.'):
        return PCM.call(method.removeprefix('speaker.'), args)
    raise ValueError('unsupported_android_method')


def read_token(path):
    path = Path(path)
    info = path.stat()
    if not stat.S_ISREG(info.st_mode) or info.st_mode & 0o077:
        raise RuntimeError('audio_token_requires_private_regular_file')
    token = path.read_text().strip()
    if not re.fullmatch('[a-f0-9]{64}', token):
        raise RuntimeError('invalid_audio_token_file')
    return token


def validate_request(request):
    if not isinstance(request, dict) or set(request) != {'jsonrpc','id','method','params'} or request['jsonrpc'] != '2.0':
        raise ValueError('invalid_audio_rpc_envelope')
    ident = request['id']
    method = request['method']
    args = request['params']
    if not isinstance(ident, str) or not re.fullmatch('[a-f0-9]{32}', ident):
        raise ValueError('invalid_audio_request_id')
    if not isinstance(method, str) or not isinstance(args, dict):
        raise ValueError('invalid_audio_method_or_params')
    shapes = {**{k:{'session'} for k in ('speaker.start','speaker.stop','ext_mic.start','ext_mic.stop','ext_mic.pull','ext_mic.pull_batch')},
              'speaker.push':{'session','sequence','pcm_b64'}, 'speaker.status':set(), 'speaker.get_volume':set(), 'speaker.set_volume':{'volume'}}
    if method not in shapes or set(args) != shapes[method]:
        raise ValueError('invalid_audio_method_or_arguments')
    if 'session' in args and (not isinstance(args['session'],str) or not re.fullmatch('[a-f0-9]{32}',args['session'])):
        raise ValueError('invalid_audio_session')
    if method == 'speaker.push':
        if type(args['sequence']) is not int or args['sequence'] < 0 or not isinstance(args['pcm_b64'],str) or len(args['pcm_b64']) > 4268:
            raise ValueError('invalid_audio_chunk')
    return ident, method, args


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(5)

    def log_message(self, fmt, *args):
        # Never echo headers, credentials, request bodies or raw request targets.
        if getattr(self, '_failed', False):
            print('[android-http] request_failed', flush=True)

    def _send(self, status, response):
        self._failed = status >= 400 or 'error' in response
        payload = json.dumps(response).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_POST(self):
        expected = 'Bearer ' + self.server.auth_token
        supplied = self.headers.get('Authorization','')
        if not hmac.compare_digest(supplied.encode(), expected.encode()):
            self.close_connection = True
            self._send(401, {'error':'unauthorized'})
            return
        ident = None
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if self.path != '/rpc' or self.headers.get('Transfer-Encoding') or not 0 < length <= 8192:
                raise ValueError('invalid_audio_request')
            request = json.loads(self.rfile.read(length))
            ident, method, args = validate_request(request)
        except (ValueError, TypeError):
            self.close_connection = True
            self._send(400, {'jsonrpc':'2.0','id':None,'error':'invalid_request'})
            return
        try:
            response = {'jsonrpc':'2.0','id':ident,'result':dispatch(method,args)}
        except Exception as exc:
            log_error('rpc',exc,credential=self.server.auth_token)
            response = {'jsonrpc':'2.0','id':ident,'error':public_error(exc)}
        self._send(200, response)


if __name__ == '__main__':
    from common import logsafe
    logsafe.install()
    credential_dir = os.environ.get('CREDENTIALS_DIRECTORY')
    token_path = Path(credential_dir)/'audio-token' if credential_dir else Path(os.environ.get('CRUZR_Y1_AUDIO_TOKEN_FILE', str(Path.home()/'.local/share/phanthy-cruzr-y1-android/audio.token')))
    token = read_token(token_path)
    # Establish only the operator-authorized ADB connection; never re-enable ADB.
    subprocess.run([ADB, 'connect', SERIAL], check=True, timeout=10)
    server = ThreadingHTTPServer(('127.0.0.1', 18750), Handler)
    server.auth_token = token
    server.daemon_threads = True
    import signal
    def terminate(signum, frame):
        for stream in (EXT_MIC, PCM):
            if stream.session:
                try: stream.call('stop', {'session': stream.session})
                except Exception as exc:
                    print('[android-shutdown] '+type(exc).__name__, flush=True)
        server.server_close()
        raise SystemExit(0)
    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGINT, terminate)
    server.serve_forever()

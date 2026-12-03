#!/usr/bin/env python3
"""Optional Jetson-host ADB bridge. Fixed methods, loopback only, no shell eval.

Run as the Jetson user whose ADB key the operator approved on the robot tablet.
Never stores SSH keys in the driver container. No playback/recording on startup.
"""
import base64
import json
import os
import re
from pathlib import Path
import subprocess
import threading
import queue
import select
import struct
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

SERIAL = os.environ.get('CRUZR_Y1_ANDROID_SERIAL', '192.168.1.111:5555')
ADB = os.environ.get('CRUZR_Y1_ADB', '/usr/bin/adb')



def adb(*args, timeout=5, binary=False):
    result = subprocess.run([ADB, '-s', SERIAL, *args], capture_output=True, timeout=timeout, check=True)
    if len(result.stdout) > 8*1024*1024:
        raise ValueError('adb_output_too_large')
    return result.stdout if binary else result.stdout.decode('utf-8', errors='replace').strip()


class PcmPlayback:
    """Bounded PCM stream with sequence/session checks and a two-second lease."""
    PATH = '/data/local/tmp/phanthy-motus-speaker.stdin'
    PID = '/data/local/tmp/phanthy-motus-speaker.pid'

    def __init__(self):
        self.lock = threading.RLock()
        self.session = None
        self.stopped_session = None
        self.process = self.thread = None
        self.event = threading.Event()
        self.buffer = queue.Queue(maxsize=30)  # three seconds at 100ms/chunk
        self.last = 0
        self.sequence = 0
        self.error = None
        self.bytes_written = 0

    def _remote_stop(self):
        script = ('p=$(cat '+self.PID+' 2>/dev/null); '
                  'case "$p" in ""|*[!0-9]*) exit 0;; esac; '
                  'if grep -q '+self.PATH+' /proc/$p/cmdline 2>/dev/null; then kill "$p"; fi')
        adb('shell', 'sh', '-c', "'"+script+"'")

    def _stop(self):
        self.event.set()
        process, thread = self.process, self.thread
        self._remote_stop()
        if process and process.poll() is None:
            process.terminate()
            try: process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill(); process.wait(timeout=2)
        if thread: thread.join(timeout=2)
        if thread and thread.is_alive():
            raise RuntimeError('speaker_writer_stop_not_confirmed')
        if process and process.stdin: process.stdin.close()
        self.stopped_session = self.session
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
                self._remote_stop()
                # ADB stdin is a socket and cannot be fopen'd through /proc/fd.
                # Relay it into a FIFO; keep a PID only for our own tinyplay.
                script = ('rm -f '+self.PATH+'; mkfifo '+self.PATH+
                          '; tinyplay '+self.PATH+' -D 0 -d 0 & p=$!; echo $p > '+self.PID+
                          '; cat > '+self.PATH+'; wait $p; r=$?; rm -f '+self.PATH+'; exit $r')
                self.process = subprocess.Popen([ADB, '-s', SERIAL, 'shell', '-T', script],
                    stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, bufsize=0)
                os.set_blocking(self.process.stdin.fileno(), False)
                self.session, self.sequence, self.last = session, 0, time.monotonic()
                self.error, self.bytes_written = None, 0
                self.event = threading.Event()
                self.thread = threading.Thread(target=self._run, daemon=True)
                self.thread.start()
                return {'state': 'ready', 'session': session}
            if action == 'status':
                return {'session': self.session, 'error': self.error, 'bytes_written': self.bytes_written,
                        'alive': bool(self.process and self.process.poll() is None)}
            if action == 'stop' and self.session is None and args.get('session') == self.stopped_session:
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
            if self.event.is_set(): return False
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
            if not self._write(header): return
            while not self.event.is_set():
                try: raw = self.buffer.get(timeout=.1)
                except queue.Empty:
                    if time.monotonic()-self.last > 2:
                        raise TimeoutError('speaker_input_lease_expired')
                    continue
                stereo = bytearray(len(raw)*2)
                stereo[0::4] = stereo[2::4] = raw[0::2]
                stereo[1::4] = stereo[3::4] = raw[1::2]
                if not self._write(stereo): break
                self.bytes_written += len(raw)
        except Exception as exc:
            self.error = type(exc).__name__+': '+str(exc)[:160]
            self.event.set()
        finally:
            try: self._remote_stop()
            except Exception as exc:
                self.error = self.error or 'speaker_stop_unconfirmed: '+type(exc).__name__
            if self.process and self.process.poll() is None:
                self.process.terminate()


PCM = PcmPlayback()


def dispatch(method, args):
    if method == 'robot.model':
        result = subprocess.run(['ssh', '-i', str(Path.home()/'.ssh/3rbadm_id'), '-o', 'BatchMode=yes',
                                 '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=5',
                                 '3rbadm@192.168.1.112',
                                 'sudo -n docker exec walker-motion.hw-1 cat /opt/walker/avatar_description/share/avatar_description/urdf/avatar_v1/avatar_v1.urdf'],
                                capture_output=True, timeout=10, check=True)
        if len(result.stdout) > 1024*1024:
            raise ValueError('model_too_large')
        return {'urdf': result.stdout.decode(), 'source': 'active_factory_avatar_v1_description',
                'meshes_available': False}
    if method == 'android.info':
        return {'model': adb('shell', 'getprop', 'ro.product.model'),
                'android': adb('shell', 'getprop', 'ro.build.version.release'),
                'brightness': adb('shell', 'settings', 'get', 'system', 'screen_brightness'),
                'audio_devices': adb('shell', 'cat', '/proc/asound/pcm'),
                'volume_control': {'available': False, 'reason': 'tablet_media_session_volume_command_not_confirmed'}}
    if method.startswith('speaker.'):
        return PCM.call(method.removeprefix('speaker.'), args)
    raise ValueError('unsupported_android_method')


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        safe = (fmt % args).encode('unicode_escape').decode()[:200]
        if getattr(self, '_failed', False):
            print('[android-http] '+safe, flush=True)

    def do_POST(self):
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if self.path != '/rpc' or not 0 < length <= 3*1024*1024:
                raise ValueError('invalid_android_request')
            request = json.loads(self.rfile.read(length))
            result = dispatch(request['method'], request.get('params') or {})
            response = {'result': result}
        except Exception as exc:
            self._failed = True
            response = {'error': type(exc).__name__+': '+str(exc)[:200]}
        payload = json.dumps(response).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)


if __name__ == '__main__':
    from common import logsafe
    logsafe.install()
    # Establish only the operator-authorized ADB connection; never re-enable ADB.
    subprocess.run([ADB, 'connect', SERIAL], check=True, timeout=10)
    server = ThreadingHTTPServer(('127.0.0.1', 18750), Handler)
    server.daemon_threads = True
    server.serve_forever()

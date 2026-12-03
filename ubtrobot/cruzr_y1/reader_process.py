"""Supervise the robot-domain reader without changing the parent's DDS environment."""
from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
import threading
from urllib.parse import urlparse


class ReaderProcess:
    def __init__(self, config):
        worker = config.get('worker', {})
        self.mode = os.environ.get('CRUZR_Y1_BACKEND', worker.get('backend', 'external_ros'))
        if self.mode not in ('external_ros', 'rosa_rpc'):
            raise ValueError('CRUZR_Y1_BACKEND must be external_ros or rosa_rpc')
        self.env = os.environ.copy()
        self.env.setdefault('CRUZR_Y1_NATIVE', '1' if config.get('native_factory', False) else '0')
        settings = config.get('external_ros', {})
        for key, variable, default in (
                ('interface', 'CRUZR_Y1_ROBOT_INTERFACE', 'eno1'),
                ('robot_ip', 'CRUZR_Y1_ROBOT_IP', '192.168.1.4'),
                ('domain_id', 'CRUZR_Y1_ROBOT_DOMAIN', 23),
                ('max_age_s', 'CRUZR_Y1_SOURCE_MAX_AGE_S', 1.0)):
            self.env.setdefault(variable, str(settings.get(key, default)))
        url = urlparse(os.environ.get('CRUZR_Y1_WORKER_URL', worker.get('url', 'http://127.0.0.1:18748')))
        if self.mode == 'external_ros':
            if url.scheme != 'http' or url.hostname != '127.0.0.1' or url.path not in ('', '/') or url.username or url.query or url.fragment:
                raise ValueError('external_ros requires an http://127.0.0.1:PORT worker URL')
            self.env['CRUZR_Y1_WORKER_PORT'] = str(url.port or 80)
        self.stopping = threading.Event()
        self.thread = None

    def __enter__(self):
        if self.mode == 'external_ros':
            self.thread = threading.Thread(target=self._supervise, name='cruzr-reader-supervisor', daemon=True)
            self.thread.start()
        return self

    def _supervise(self):
        while not self.stopping.is_set():
            process = None
            try:
                process = subprocess.Popen([sys.executable, str(Path(__file__).with_name('external_ros.py'))],
                                           env=self.env)
                while not self.stopping.wait(0.5):
                    if process.poll() is not None:
                        print(f'[external-ros] reader exited ({process.returncode}); retry in 5s', flush=True)
                        break
            except OSError as exc:
                print(f'[external-ros] reader launch failed: {type(exc).__name__}; retry in 5s', flush=True)
            finally:
                if process is not None and process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=3)
            self.stopping.wait(5)

    def __exit__(self, *args):
        self.stopping.set()
        if self.thread is not None:
            self.thread.join(timeout=8)

"""Parent-side supervision. One task owns the child from spawn through reap."""
import asyncio
import logging
from pathlib import Path
import sys

import aiohttp

from . import DEFAULT_PORT

LOG = logging.getLogger(__name__)


class Runtime:
    MAX_RESTARTS = 3
    PROBE_INTERVAL = 1
    START_TIMEOUT = 10
    STOP_TIMEOUT = 5

    def __init__(self, port=DEFAULT_PORT):
        self.port = port
        self.state = 'stopped'
        self.restarts = 0
        self._task = None
        self._stop = asyncio.Event()
        self._lock = asyncio.Lock()
        self._closed = False

    def info(self):
        return {'state': self.state, 'restarts': self.restarts,
                'port': self.port, 'motion_sent': False}

    async def call(self, action):
        if action == 'info':
            return self.info()
        async with self._lock:
            if self._closed:
                raise ValueError('RUA is shutting down')
            if action == 'start':
                if self._task is None or self._task.done():
                    self._stop.clear()
                    self.restarts = 0
                    self.state = 'starting'
                    self._task = asyncio.create_task(self._supervise())
            elif action == 'stop':
                await self._shutdown()
            else:
                raise ValueError('Unsupported RUA action')
            return self.info()

    async def close(self):
        async with self._lock:
            self._closed = True
            await self._shutdown()

    async def _shutdown(self):
        self.state = 'stopping'
        self._stop.set()
        if self._task:
            await asyncio.shield(self._task)
        self.state = 'stopped'

    async def _delay(self, seconds):
        try:
            await asyncio.wait_for(self._stop.wait(), seconds)
        except asyncio.TimeoutError:
            pass

    async def _supervise(self):
        while not self._stop.is_set():
            self.state = 'starting'
            try:
                await self._run_once()
            except Exception:
                LOG.exception('RUA child unavailable')
            if self._stop.is_set():
                return
            if self.restarts >= self.MAX_RESTARTS:
                self.state = 'failed'
                return
            self.state = 'restarting'
            await self._delay(2 ** self.restarts)
            if not self._stop.is_set():
                self.restarts += 1

    async def _run_once(self):
        child = await asyncio.create_subprocess_exec(
            sys.executable, '-m', 'rua', '--port', str(self.port),
            cwd=Path(__file__).resolve().parents[1],
            stdin=asyncio.subprocess.DEVNULL)
        try:
            timeout = aiohttp.ClientTimeout(total=1)
            async with aiohttp.ClientSession(timeout=timeout, trust_env=False) as session:
                await self._monitor(child, session)
        finally:
            if child.returncode is None:
                try:
                    child.terminate()
                    await asyncio.wait_for(child.wait(), self.STOP_TIMEOUT)
                except asyncio.TimeoutError:
                    child.kill()
                except ProcessLookupError:
                    pass
            await child.wait()

    async def _monitor(self, child, session):
        loop = asyncio.get_running_loop()
        deadline = loop.time() + self.START_TIMEOUT
        url = f'http://127.0.0.1:{self.port}/health'
        expected = {'service': 'rua', 'pid': child.pid, 'state': 'ready'}
        while not self._stop.is_set():
            if child.returncode is not None:
                raise RuntimeError(f'RUA exited with code {child.returncode}')
            try:
                async with session.get(url, allow_redirects=False) as response:
                    if response.status != 200 or await response.json() != expected:
                        raise RuntimeError('Unexpected RUA health response')
            except (aiohttp.ClientError, asyncio.TimeoutError, ValueError):
                if loop.time() >= deadline:
                    raise RuntimeError('RUA health check timed out')
                if self.state == 'ready':
                    self.state = 'unhealthy'
                await self._delay(.25)
            else:
                if self.state != 'ready':
                    LOG.info('RUA ready on loopback:%d', self.port)
                self.state = 'ready'
                deadline = loop.time() + self.START_TIMEOUT
                await self._delay(self.PROBE_INTERVAL)

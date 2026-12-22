"""Subprocess supervisor and HTTP client for the standalone RUA service."""

import asyncio
import logging
import os
from pathlib import Path
import sys
import time

import aiohttp

from . import HOST, PORT

LOG = logging.getLogger('tron2.rua')
PACKAGE_ROOT = Path(__file__).resolve().parent.parent

STARTUP_TIMEOUT = 15.0
STARTUP_POLL = 0.15
HEALTH_INTERVAL = 2.0
HEALTH_TIMEOUT = 2.0
MAX_HEALTH_FAILURES = 2
REQUEST_TIMEOUT = 8.0
STOP_TIMEOUT = 5.0
RESTART_DELAY = 2.0


class Runtime:
    """Supervise the RUA child process and forward card requests over loopback HTTP."""

    def __init__(self, host=HOST, port=PORT, *,
                 health_interval=HEALTH_INTERVAL,
                 restart_delay=RESTART_DELAY,
                 env=None):
        self.host = host
        self.port = port
        self.health_interval = health_interval
        self.restart_delay = restart_delay
        self._env = env
        self._base_url = f'http://127.0.0.1:{port}'
        self._session = None
        self._process = None
        self._task = None
        self._ready = False
        self._closing = False
        self.restarts = 0

    @property
    def ready(self):
        return self._ready and self._process is not None and self._process.returncode is None

    def health(self):
        pid = self._process.pid if self._process and self._process.returncode is None else None
        return {
            'ready': self.ready,
            'pid': pid,
            'restarts': self.restarts,
            'host': self.host,
            'port': self.port,
        }

    def start(self):
        if self._task is not None and not self._task.done():
            return self._task
        self._closing = False
        self._task = asyncio.create_task(self._supervise(), name='rua-supervisor')
        return self._task

    async def close(self):
        self._closing = True
        self._ready = False
        task, self._task = self._task, None
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        if self._process is not None:
            await self._stop_process(self._process)
            self._process = None
        if self._session is not None:
            await self._session.close()
            self._session = None

    async def _supervise(self):
        self._session = aiohttp.ClientSession(
            trust_env=False,
            timeout=aiohttp.ClientTimeout(total=REQUEST_TIMEOUT),
        )
        try:
            while not self._closing:
                try:
                    await self._run_once()
                except asyncio.CancelledError:
                    raise
                except Exception as exc:
                    LOG.warning('RUA subprocess failed: %s', exc)
                if self._closing:
                    break
                self.restarts += 1
                LOG.info('Restarting RUA subprocess in %ss (restart #%s)',
                         self.restart_delay, self.restarts)
                await asyncio.sleep(self.restart_delay)
        except asyncio.CancelledError:
            pass
        finally:
            self._ready = False
            if self._process is not None:
                await self._stop_process(self._process)
                self._process = None
            if self._session is not None:
                await self._session.close()
                self._session = None

    async def _run_once(self):
        env = {**os.environ, **self._env} if self._env else None
        process = await asyncio.create_subprocess_exec(
            sys.executable, '-m', 'rua',
            '--host', self.host,
            '--port', str(self.port),
            cwd=str(PACKAGE_ROOT),
            env=env,
        )
        self._process = process
        exited = asyncio.create_task(process.wait())
        try:
            await self._wait_ready(process)
            self._ready = True
            LOG.info('RUA subprocess ready (pid=%s, listen=%s:%s)',
                     process.pid, self.host, self.port)
            await self._monitor(process, exited)
        finally:
            self._ready = False
            if not exited.done():
                exited.cancel()
                await asyncio.gather(exited, return_exceptions=True)
            await self._stop_process(process)
            self._process = None

    async def _probe(self, expected_pid):
        try:
            async with self._session.get(
                self._base_url + '/api/health',
                timeout=aiohttp.ClientTimeout(total=HEALTH_TIMEOUT),
            ) as response:
                if response.status != 200:
                    return False
                data = await response.json()
                return data.get('ready') is True and data.get('pid') == expected_pid
        except (aiohttp.ClientError, asyncio.TimeoutError, ValueError):
            return False

    async def _wait_ready(self, process):
        deadline = time.monotonic() + STARTUP_TIMEOUT
        while time.monotonic() < deadline:
            if process.returncode is not None:
                raise RuntimeError(f'RUA exited during startup (code={process.returncode})')
            if await self._probe(process.pid):
                return
            await asyncio.sleep(STARTUP_POLL)
        raise TimeoutError(f'RUA startup timed out after {STARTUP_TIMEOUT}s')

    async def _monitor(self, process, exited):
        failures = 0
        while not self._closing and not exited.done():
            await asyncio.wait({exited}, timeout=self.health_interval)
            if exited.done():
                LOG.warning('RUA subprocess exited unexpectedly (code=%s)', exited.result())
                return
            if await self._probe(process.pid):
                if failures:
                    LOG.info('RUA health check recovered (pid=%s)', process.pid)
                self._ready = True
                failures = 0
            else:
                failures += 1
                self._ready = False
                LOG.warning('RUA health check failed (%s/%s)', failures, MAX_HEALTH_FAILURES)
                if failures >= MAX_HEALTH_FAILURES:
                    LOG.warning('RUA unresponsive, restarting subprocess (pid=%s)', process.pid)
                    return

    async def _stop_process(self, process):
        if process.returncode is not None:
            return
        process.terminate()
        try:
            await asyncio.wait_for(process.wait(), timeout=STOP_TIMEOUT)
        except asyncio.TimeoutError:
            LOG.warning('RUA did not exit on SIGTERM, sending SIGKILL (pid=%s)', process.pid)
            process.kill()
            await process.wait()

    async def request(self, method, path, body=None):
        if not self.ready or self._session is None:
            raise ValueError('RUA 服务尚未就绪')
        try:
            async with self._session.request(
                method, f'{self._base_url}/api/{path}', json=body
            ) as response:
                data = await response.json()
                if response.status >= 400:
                    raise ValueError(data.get('error') or data.get('detail') or f'RUA HTTP {response.status}')
                return data
        except (aiohttp.ClientError, asyncio.TimeoutError) as exc:
            raise ValueError('RUA 服务暂时不可用') from exc

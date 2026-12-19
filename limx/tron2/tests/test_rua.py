"""Offline MCP contract and real subprocess lifecycle, without robot I/O."""
import asyncio
from pathlib import Path
import socket
import sys
import unittest
from unittest.mock import patch

import aiohttp

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from device import Adapter
from rua.runtime import Runtime
from test_sensors import settings


class RuaTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            self.port = sock.getsockname()[1]
        self.runtime = Runtime(self.port)
        self.runtime.PROBE_INTERVAL = .05
        self.addAsyncCleanup(self.runtime.close)
        self.adapter = Adapter(None, settings(enabled_cards=['joints', 'rua']))
        self.adapter.rua_runtime = self.runtime

    async def wait_state(self, state):
        async def wait():
            while self.runtime.state != state:
                await asyncio.sleep(.05)
        await asyncio.wait_for(wait(), 8)

    async def test_contract(self):
        card = next(t for t in self.adapter.tools() if t['name'] == 'rua')
        self.assertEqual(card['type'], 'actuator')
        call = self.adapter.execute_tool
        data = await call('rua', {'instance_id': 'test', '_trace_id': 'check'})
        self.assertEqual(data['state'], 'stopped')
        self.assertFalse(data['motion_sent'])
        for args in ({'action': 'move'}, {'port': 1}, {'_trace_id': 123}):
            with self.assertRaises(ValueError):
                await call('rua', args)
        disabled = Adapter(None, settings(enabled_cards=['joints']))
        self.assertNotIn('rua', [t['name'] for t in disabled.tools()])
        with self.assertRaises(ValueError):
            await disabled.execute_tool('rua', {'action': 'start'})

    async def test_lifecycle(self):
        call = self.adapter.execute_tool
        children = []
        spawn = asyncio.create_subprocess_exec

        async def capture(*args, **kwargs):
            child = await spawn(*args, **kwargs)
            children.append(child)
            return child

        with patch('asyncio.create_subprocess_exec', capture):
            await asyncio.gather(*(call('rua', {'action': 'start'}) for _ in range(2)))
            await self.wait_state('ready')
        self.assertEqual(len(children), 1)
        url = f'http://127.0.0.1:{self.port}'
        async with aiohttp.ClientSession() as client:
            async with client.get(url) as resp:
                self.assertIn('TRON2', await resp.text())
            async with client.get(url + '/health') as resp:
                pid = (await resp.json())['pid']
        self.assertEqual(pid, children[0].pid)
        children[0].kill()
        await self.wait_state('restarting')
        await self.wait_state('ready')
        self.assertEqual(self.runtime.restarts, 1)
        self.assertEqual((await call('rua', {'action': 'stop'}))['state'], 'stopped')
        with self.assertRaises(OSError):
            await asyncio.open_connection('127.0.0.1', self.port)
        await self.runtime.call('start')
        await self.wait_state('ready')
        await self.runtime.close()
        with self.assertRaises(ValueError):
            await self.runtime.call('start')

    async def test_port_conflict_is_local_to_rua(self):
        self.runtime.MAX_RESTARTS = 0
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', self.port))
            sock.listen()
            await self.runtime.call('start')
            await self.wait_state('failed')
        self.assertIn('joints', [tool['name'] for tool in self.adapter.tools()])

"""Tests for the decoupled RUA card, subprocess supervisor, and standalone Web shell."""

import asyncio
import json
import os
from pathlib import Path
import signal
import socket
import sys
import time
import unittest

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER))

import aiohttp
from aiohttp import web

from device import Adapter
from rua import HOST, PORT, card
from rua.app import TaskService, create_app
from rua.runtime import Runtime


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


async def wait_until(predicate, timeout=8.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        await asyncio.sleep(0.05)
    raise AssertionError('Condition not met before timeout')


def make_settings(enabled_cards):
    return {
        'serial': 'DACH_TRON2A_TEST',
        'url': 'ws://127.0.0.1:5000',
        'poll_interval_seconds': 0.5,
        'response_timeout_seconds': 5,
        'stale_after_seconds': 5,
        'enabled_cards': enabled_cards,
    }


class CardSchemaTests(unittest.TestCase):
    def test_defaults_and_card_schema(self):
        self.assertEqual(HOST, '0.0.0.0')
        self.assertEqual(PORT, 15795)

        spec = card.tool()
        self.assertEqual(spec['name'], 'rua')
        self.assertEqual(spec['type'], 'actuator')
        self.assertFalse(spec['multiInstance'])

        schema = spec['inputSchema']
        self.assertEqual(schema['required'], ['action'])
        self.assertEqual(set(schema['properties']), {'action', 'instruction'})
        self.assertNotIn('instance_id', schema['properties'])
        self.assertNotIn('_trace_id', schema['properties'])
        self.assertEqual(schema['properties']['action']['enum'], ['run', 'status', 'cancel'])
        self.assertNotIn('oneOf', schema['properties']['action'])
        self.assertEqual(set(schema['x-action-params']), {'run', 'status', 'cancel'})
        self.assertEqual(schema['x-action-params']['run']['params'], ['instruction'])
        self.assertTrue(schema['x-action-params']['status']['readOnly'])

    def test_command_mapping(self):
        self.assertEqual(card.command('run', {'instruction': 'hello'}),
                         {'action': 'run', 'instruction': 'hello'})
        for action in ('status', 'cancel', 'start', 'stop', 'info'):
            self.assertEqual(card.command(action, {'instruction': 'ignored'}), {'action': action})
        with self.assertRaises(ValueError):
            card.command('unknown', {})

    def test_disabled_rua_not_registered(self):
        adapter = Adapter(lambda *args: None, make_settings(['joints']))
        self.assertIsNone(adapter.rua)
        self.assertNotIn('rua', {t['name'] for t in adapter.tools()})


class StandaloneAppTests(unittest.IsolatedAsyncioTestCase):
    def test_task_service_state_transitions(self):
        svc = TaskService()
        self.assertEqual(svc.status(), {'state': 'idle', 'instruction': ''})
        self.assertEqual(svc.run('  递一杯水  '), {'state': 'running', 'instruction': '递一杯水'})
        self.assertEqual(svc.run('换一个任务'), {'state': 'running', 'instruction': '换一个任务'})
        self.assertEqual(svc.cancel(), {'state': 'idle', 'instruction': ''})
        with self.assertRaises(ValueError):
            svc.run('   ')

    async def test_web_routes(self):
        app = create_app()
        runner = web.AppRunner(app, access_log=None)
        await runner.setup()
        port = free_port()
        await web.TCPSite(runner, '127.0.0.1', port).start()
        base = f'http://127.0.0.1:{port}'
        try:
            async with aiohttp.ClientSession(trust_env=False) as session:
                async with session.get(base + '/') as res:
                    self.assertEqual(res.status, 200)
                    self.assertIn('RUA', await res.text())

                async with session.get(base + '/api/health') as res:
                    self.assertEqual(res.status, 200)
                    health = await res.json()
                    self.assertTrue(health['ready'])
                    self.assertEqual(health['pid'], os.getpid())

                async with session.get(base + '/api/status') as res:
                    self.assertEqual(await res.json(), {'state': 'idle', 'instruction': ''})

                async with session.post(base + '/api/run', json={'instruction': '测试任务'}) as res:
                    self.assertEqual(res.status, 200)
                    self.assertEqual(await res.json(), {'state': 'running', 'instruction': '测试任务'})

                async with session.post(base + '/api/run', json={'instruction': '  '}) as res:
                    self.assertEqual(res.status, 400)

                async with session.post(base + '/api/cancel', json={}) as res:
                    self.assertEqual(res.status, 200)
                    self.assertEqual(await res.json(), {'state': 'idle', 'instruction': ''})
        finally:
            await runner.cleanup()


class SubprocessAndMotusTests(unittest.IsolatedAsyncioTestCase):
    async def test_supervisor_motus_card_and_crash_recovery(self):
        rua_port = free_port()
        mcp_port = free_port()
        adapter = Adapter(lambda *args: None, make_settings(['joints', 'rua']))
        adapter.rua = Runtime(host='127.0.0.1', port=rua_port,
                              health_interval=0.2, restart_delay=0.2)
        adapter.rua.start()

        app = web.Application()
        app.router.add_post('/mcp', adapter.rpc)
        app.router.add_get('/health', adapter.health)
        runner = web.AppRunner(app, access_log=None)
        await runner.setup()
        await web.TCPSite(runner, '127.0.0.1', mcp_port).start()

        mcp_url = f'http://127.0.0.1:{mcp_port}/mcp'
        rua_url = f'http://127.0.0.1:{rua_port}'

        try:
            await wait_until(lambda: adapter.rua.ready)
            first_pid = adapter.rua.health()['pid']
            self.assertIsNotNone(first_pid)
            self.assertEqual(adapter.rua.health()['restarts'], 0)

            async with aiohttp.ClientSession(trust_env=False) as session:
                async def mcp_call(method, params=None):
                    async with session.post(mcp_url, json={
                        'jsonrpc': '2.0', 'id': 1, 'method': method, 'params': params or {},
                    }) as res:
                        return (await res.json())['result']

                tools = (await mcp_call('tools/list'))['tools']
                self.assertIn('rua', {t['name'] for t in tools})

                # Status via Motus starts idle.
                reply = await mcp_call('tools/call', {'name': 'rua', 'arguments': {'action': 'status'}})
                self.assertFalse(reply['isError'])
                self.assertEqual(json.loads(reply['content'][0]['text']), {'state': 'idle'})

                # Run via Motus (including Core-injected metadata) updates shared Web state.
                reply = await mcp_call('tools/call', {'name': 'rua', 'arguments': {
                    'action': 'run', 'instruction': '去桌面拿水',
                    'instance_id': 'canvas-1', '_trace_id': 'trace-1',
                }})
                self.assertFalse(reply['isError'])
                self.assertEqual(json.loads(reply['content'][0]['text']), {'state': 'running'})

                async with session.get(rua_url + '/api/status') as res:
                    self.assertEqual(await res.json(), {'state': 'running', 'instruction': '去桌面拿水'})

                # Canvas start/stop lifecycle does not cancel the shared task.
                for action, expected in (('start', 'ready'), ('stop', 'idle')):
                    reply = await mcp_call('tools/call', {'name': 'rua', 'arguments': {'action': action}})
                    self.assertFalse(reply['isError'])
                    self.assertEqual(json.loads(reply['content'][0]['text']), {'state': expected})

                async with session.get(rua_url + '/api/status') as res:
                    self.assertEqual((await res.json())['state'], 'running')

                # Empty instruction fails cleanly.
                reply = await mcp_call('tools/call', {'name': 'rua', 'arguments': {
                    'action': 'run', 'instruction': '   ',
                }})
                self.assertTrue(reply['isError'])

                # Cancel via Motus clears Web state.
                reply = await mcp_call('tools/call', {'name': 'rua', 'arguments': {'action': 'cancel'}})
                self.assertFalse(reply['isError'])
                self.assertEqual(json.loads(reply['content'][0]['text']), {'state': 'idle'})

                async with session.get(rua_url + '/api/status') as res:
                    self.assertEqual(await res.json(), {'state': 'idle', 'instruction': ''})

                # Kill child process and verify automatic supervisor restart.
                os.kill(first_pid, signal.SIGKILL)
                await wait_until(lambda: adapter.rua.ready and adapter.rua.health()['pid'] != first_pid)
                second_pid = adapter.rua.health()['pid']
                self.assertNotEqual(second_pid, first_pid)
                self.assertGreaterEqual(adapter.rua.health()['restarts'], 1)

                # Health endpoint includes RUA supervisor status.
                async with session.get(f'http://127.0.0.1:{mcp_port}/health') as res:
                    health = await res.json()
                    self.assertTrue(health['rua']['ready'])
                    self.assertEqual(health['rua']['pid'], second_pid)
        finally:
            await runner.cleanup()
            await adapter.rua.close()

        # Verify subprocess is cleanly terminated on close().
        self.assertFalse(adapter.rua.ready)
        self.assertIsNone(adapter.rua.health()['pid'])
        with self.assertRaises(ProcessLookupError):
            os.kill(second_pid, 0)

    async def test_unready_request_and_unhealthy_restart(self):
        runtime = Runtime(host='127.0.0.1', port=free_port(),
                          health_interval=0.1, restart_delay=0.1)
        with self.assertRaises(ValueError):
            await runtime.request('GET', 'status')

        runtime.start()
        try:
            await wait_until(lambda: runtime.ready)
            first_pid = runtime.health()['pid']

            # Simulate consecutive failed health probes on a live child.
            original_probe = runtime._probe
            async def failing_probe(expected_pid):
                if expected_pid == first_pid:
                    return False
                return await original_probe(expected_pid)
            runtime._probe = failing_probe

            await wait_until(lambda: runtime.ready and runtime.health()['pid'] != first_pid)
            self.assertGreaterEqual(runtime.health()['restarts'], 1)
        finally:
            await runtime.close()


if __name__ == '__main__':
    unittest.main()

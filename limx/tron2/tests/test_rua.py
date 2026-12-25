"""Integration, architecture-boundary, and subprocess supervision tests for RUA."""

import ast
import asyncio
import json
import os
from pathlib import Path
import signal
import socket
import sys
import tempfile
import time
import unittest

DRIVER = Path(__file__).resolve().parents[1]
RUA_DIR = DRIVER / 'rua'
sys.path.insert(0, str(DRIVER))

import aiohttp
from aiohttp import web
from fastapi.testclient import TestClient

from device import Adapter
from rua import HOST, PORT, card
from rua.app import create_app
from rua.modules.robot.config import AppConfig
from rua.runtime import Runtime

MODULES = ('models', 'robot', 'agent', 'harness', 'tools', 'recorder')


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


async def wait_until(predicate, timeout=15.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        await asyncio.sleep(0.1)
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


def _imported_targets(path: Path):
    tree = ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
    imports = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                imports.append((0, alias.name))
        elif isinstance(node, ast.ImportFrom):
            imports.append((node.level, node.module or ''))
    return imports


class ArchitectureBoundaryTests(unittest.TestCase):
    def test_core_imports_zero_business_modules(self):
        for py in (RUA_DIR / 'core').rglob('*.py'):
            for level, mod in _imported_targets(py):
                self.assertNotIn('modules', mod.split('.'), f'{py} imports business module {mod}')
                self.assertNotIn('card', mod.split('.'), f'{py} imports parent card.py')
                self.assertNotIn('runtime', mod.split('.'), f'{py} imports parent runtime.py')

    def test_modules_have_zero_sibling_imports(self):
        for name in MODULES:
            siblings = set(MODULES) - {name}
            mod_dir = RUA_DIR / 'modules' / name
            for py in mod_dir.rglob('*.py'):
                rel_depth = len(py.relative_to(mod_dir).parts)
                for level, mod in _imported_targets(py):
                    parts = [p for p in mod.split('.') if p]
                    # Check absolute imports of sibling modules
                    if level == 0 and 'modules' in parts:
                        idx = parts.index('modules')
                        if idx + 1 < len(parts):
                            self.assertNotIn(parts[idx + 1], siblings,
                                             f'{py} imports sibling module {mod}')
                    # Check relative imports escaping the module root
                    if level > rel_depth and parts:
                        first = parts[0]
                        if first == 'modules' and len(parts) > 1:
                            self.assertNotIn(parts[1], siblings,
                                             f'{py} relative-imports sibling {mod}')
                        else:
                            self.assertNotIn(first, siblings,
                                             f'{py} relative-imports sibling {mod}')

    def test_public_repo_hygiene_and_no_defensive_headers(self):
        forbidden = (
            'nxtpath',
            'sk-ndt',
            '10.110.11',
            'DACH_TRON2A_379',
            '262822305529',
            'X-RUA-Control',
            'x-rua-control',
        )
        for path in RUA_DIR.rglob('*'):
            if not path.is_file() or '__pycache__' in path.parts:
                continue
            if path.suffix not in ('.py', '.js', '.html', '.css', '.txt'):
                continue
            text = path.read_text(encoding='utf-8')
            for needle in forbidden:
                self.assertNotIn(needle, text, f'Forbidden token {needle!r} found in {path}')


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


class FullAppCompositionTests(unittest.TestCase):
    def test_all_six_modules_and_motus_bridge_mount_cleanly(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg = AppConfig(mock_robot=True, tron4_bridge_enabled=False)
            app = create_app(Path(tmp), robot_config=cfg)
            with TestClient(app) as client:
                # Shell & health
                res = client.get('/')
                self.assertEqual(res.status_code, 200)
                self.assertIn('RUA', res.text)

                health = client.get('/api/health').json()
                self.assertTrue(health['ready'])
                self.assertTrue(health['ok'])
                self.assertEqual(health['pid'], os.getpid())
                self.assertEqual(set(health['modules']), set(MODULES))

                # All 6 tabs and their Shadow DOM entry scripts
                tabs = client.get('/api/modules').json()['modules']
                self.assertEqual([t['id'] for t in tabs], list(MODULES))
                for tab in tabs:
                    js = client.get(tab['entry'])
                    self.assertEqual(js.status_code, 200, f'Missing JS entry for {tab["id"]}')

                # Each module's primary read endpoint responds 200 with open access
                self.assertEqual(client.get('/api/models').status_code, 200)
                self.assertTrue(client.get('/api/robot/state').json()['can_control'])
                self.assertTrue(client.get('/api/agent/status').json()['can_control'])
                self.assertTrue(client.get('/api/harness').json()['can_edit'])
                self.assertTrue(client.get('/api/tools').json()['can_edit'])
                self.assertTrue(client.get('/api/recorder/status').json()['can_control'])

                # Stateless /mcp lists all 18 tools
                mcp = client.post('/mcp', json={'jsonrpc': '2.0', 'id': 1, 'method': 'tools/list'}).json()
                self.assertEqual(len(mcp['result']['tools']), 15)  # 3 calibration tools auto-disabled until calibrated

                # Motus bridge routes
                self.assertEqual(client.get('/api/status').json(), {'state': 'idle', 'instruction': ''})
                self.assertEqual(client.post('/api/cancel', json={}).json(), {'state': 'idle', 'instruction': ''})
                # Running without a configured model returns 400 cleanly
                bad = client.post('/api/run', json={'instruction': '测试指令'})
                self.assertEqual(bad.status_code, 400)
                self.assertIn('error', bad.json())


class SubprocessAndMotusTests(unittest.IsolatedAsyncioTestCase):
    async def test_supervisor_motus_card_and_crash_recovery(self):
        rua_port = free_port()
        mcp_port = free_port()
        with tempfile.TemporaryDirectory() as tmp:
            adapter = Adapter(lambda *args: None, make_settings(['joints', 'rua']))
            adapter.rua = Runtime(
                host='127.0.0.1',
                port=rua_port,
                health_interval=0.2,
                restart_delay=0.2,
                env={
                    'TRON2_RUA_DATA_DIR': tmp,
                    'RUA_MOCK_ROBOT': '1',
                    'TRON4_BRIDGE_ENABLED': '0',
                },
            )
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

                    # All 6 Web modules are live on the child port
                    async with session.get(rua_url + '/api/modules') as res:
                        self.assertEqual(res.status, 200)
                        ids = [m['id'] for m in (await res.json())['modules']]
                        self.assertEqual(ids, list(MODULES))

                    # Status via Motus starts idle
                    reply = await mcp_call('tools/call', {'name': 'rua', 'arguments': {'action': 'status'}})
                    self.assertFalse(reply['isError'])
                    self.assertEqual(json.loads(reply['content'][0]['text']), {'state': 'idle'})

                    # Canvas start/stop lifecycle returns ready/idle
                    for action, expected in (('start', 'ready'), ('stop', 'idle')):
                        reply = await mcp_call('tools/call', {'name': 'rua', 'arguments': {
                            'action': action, 'instance_id': 'canvas-1', '_trace_id': 'trace-1',
                        }})
                        self.assertFalse(reply['isError'])
                        self.assertEqual(json.loads(reply['content'][0]['text']), {'state': expected})

                    # Run without model returns clean error via Motus
                    reply = await mcp_call('tools/call', {'name': 'rua', 'arguments': {
                        'action': 'run', 'instruction': '去桌面拿水',
                    }})
                    self.assertTrue(reply['isError'])

                    # Cancel via Motus returns idle
                    reply = await mcp_call('tools/call', {'name': 'rua', 'arguments': {'action': 'cancel'}})
                    self.assertFalse(reply['isError'])
                    self.assertEqual(json.loads(reply['content'][0]['text']), {'state': 'idle'})

                    # Kill child process and verify automatic supervisor restart
                    os.kill(first_pid, signal.SIGKILL)
                    await wait_until(lambda: adapter.rua.ready and adapter.rua.health()['pid'] != first_pid)
                    second_pid = adapter.rua.health()['pid']
                    self.assertNotEqual(second_pid, first_pid)
                    self.assertGreaterEqual(adapter.rua.health()['restarts'], 1)

                    # Health endpoint includes RUA supervisor status
                    async with session.get(f'http://127.0.0.1:{mcp_port}/health') as res:
                        health = await res.json()
                        self.assertTrue(health['rua']['ready'])
                        self.assertEqual(health['rua']['pid'], second_pid)
            finally:
                await runner.cleanup()
                await adapter.rua.close()

            # Verify subprocess is cleanly terminated on close()
            self.assertFalse(adapter.rua.ready)
            self.assertIsNone(adapter.rua.health()['pid'])
            with self.assertRaises(ProcessLookupError):
                os.kill(second_pid, 0)

    async def test_unready_request_and_unhealthy_restart(self):
        with tempfile.TemporaryDirectory() as tmp:
            runtime = Runtime(
                host='127.0.0.1',
                port=free_port(),
                health_interval=0.15,
                restart_delay=0.15,
                env={
                    'TRON2_RUA_DATA_DIR': tmp,
                    'RUA_MOCK_ROBOT': '1',
                    'TRON4_BRIDGE_ENABLED': '0',
                },
            )
            with self.assertRaises(ValueError):
                await runtime.request('GET', 'status')

            runtime.start()
            try:
                await wait_until(lambda: runtime.ready)
                first_pid = runtime.health()['pid']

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

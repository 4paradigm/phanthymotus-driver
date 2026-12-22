"""Unit tests for the decoupled S4 RUA `tools` module and stateless MCP endpoint."""

from __future__ import annotations

import ast
import asyncio
import base64
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

from fastapi.testclient import TestClient
import httpx
import pytest

from limx.tron2.rua.core import TOOL_KIND_LABELS, ToolError, create_shell
from limx.tron2.rua.modules.tools import Tools, VERSIONS

ROOT = '/api/tools'


@dataclass
class FakeTool:
    name: str
    title: str
    description: str
    kind: str = 'primitive'
    modifies_robot_state: bool = True
    requires_calibration: bool = False
    enabled: bool = True
    input_schema: Dict[str, Any] = field(
        default_factory=lambda: {
            'type': 'object',
            'properties': {},
            'required': [],
            'additionalProperties': False,
        }
    )

    def to_mcp_definition(self) -> Dict[str, Any]:
        return {
            'name': self.name,
            'description': self.description,
            'inputSchema': self.input_schema,
        }

    def to_anthropic_definition(self) -> Dict[str, Any]:
        return {
            'name': self.name,
            'description': self.description,
            'input_schema': self.input_schema,
        }

    def to_openai_definition(self) -> Dict[str, Any]:
        return {
            'type': 'function',
            'name': self.name,
            'description': self.description,
            'parameters': self.input_schema,
        }

    def to_admin_dict(self) -> Dict[str, Any]:
        return {
            'name': self.name,
            'title': self.title,
            'description': self.description,
            'kind': self.kind,
            'kind_label': TOOL_KIND_LABELS.get(self.kind, self.kind),
            'modifies_robot_state': self.modifies_robot_state,
            'requires_calibration': self.requires_calibration,
            'enabled': self.enabled,
            'unit_notes': '',
            'pipeline': 'mock',
            'source_module': 'tests.fake',
            'dependencies': [],
            'input_schema': self.input_schema,
            'definitions': {
                'mcp': self.to_mcp_definition(),
                'anthropic': self.to_anthropic_definition(),
                'openai': self.to_openai_definition(),
            },
        }


class MockController:
    """Lightweight RobotControllerPort implementation for unit tests."""

    def __init__(self) -> None:
        self.operator_task: Optional[asyncio.Task[Any]] = None
        self.operator_stop: Optional[asyncio.Event] = None
        self.claim_count: int = 0
        self.release_count: int = 0
        self.cancel_count: int = 0

    async def get_state(self, *, fresh: bool = False) -> Dict[str, Any]:
        return {'connected': True, 'fresh': fresh}

    async def capture_cameras(self, cameras: Optional[List[str]] = None, **kwargs: Any) -> Dict[str, Any]:
        return {'images': []}

    def claim(self, stop_event: asyncio.Event) -> None:
        if self.operator_task is not None:
            raise RuntimeError('already claimed')
        self.operator_task = asyncio.current_task()
        self.operator_stop = stop_event
        self.claim_count += 1

    def release(self) -> None:
        if self.operator_task is asyncio.current_task():
            self.operator_task = None
            self.operator_stop = None
        self.release_count += 1

    async def cancel_motion(self) -> Dict[str, Any]:
        self.cancel_count += 1
        if self.operator_stop is not None:
            self.operator_stop.set()
        return {'cancelled': True, 'message': '已取消独立工具动作'}


class MockRegistry:
    """Lightweight ToolRegistryPort implementation for unit tests."""

    def __init__(self, controller: MockController) -> None:
        self.controller = controller
        self.tools: Dict[str, FakeTool] = {
            'annotate_image_grid': FakeTool(
                name='annotate_image_grid',
                title='网格标注头图',
                description='Read-only perception tool returning an image',
                kind='perception',
                modifies_robot_state=False,
            ),
            'control_left_gripper': FakeTool(
                name='control_left_gripper',
                title='左夹爪控制',
                description='Moves left gripper',
                kind='primitive',
                modifies_robot_state=True,
                input_schema={
                    'type': 'object',
                    'properties': {
                        'opening_mm': {'type': 'number', 'minimum': 0, 'maximum': 80},
                    },
                    'required': ['opening_mm'],
                    'additionalProperties': False,
                },
            ),
            'pixel_to_3d': FakeTool(
                name='pixel_to_3d',
                title='像素反投影',
                description='Requires head calibration',
                kind='math_planning',
                modifies_robot_state=False,
                requires_calibration=True,
                enabled=False,
            ),
        }
        self.history: List[Dict[str, Any]] = []
        self.calibration_data: Optional[Dict[str, Any]] = {'calibrated': False, 'points': []}
        self.handlers: Dict[str, Any] = {}
        self.last_solve_kwargs: Optional[Dict[str, Any]] = None
        self.sample_error: Optional[ToolError] = None
        self.solve_error: Optional[ToolError] = None
        self.clear_error: Optional[ToolError] = None

    def list_tools(self, *, include_disabled: bool = False) -> List[FakeTool]:
        items = list(self.tools.values())
        return items if include_disabled else [t for t in items if t.enabled]

    def list_admin_tools(self) -> List[Dict[str, Any]]:
        return [t.to_admin_dict() for t in self.tools.values()]

    def get_tool(self, name: str) -> FakeTool:
        if name not in self.tools:
            raise ToolError(f'未找到 Tool: {name}', code='tool_not_found', http_status=404)
        return self.tools[name]

    def summary(self) -> Dict[str, Any]:
        all_tools = list(self.tools.values())
        enabled = [t for t in all_tools if t.enabled]
        return {
            'total_tools': len(all_tools),
            'enabled_tools': len(enabled),
            'disabled_tools': len(all_tools) - len(enabled),
            'enabled_names': [t.name for t in enabled],
        }

    def set_tool_enabled(self, name: str, enabled: bool) -> Dict[str, Any]:
        tool = self.get_tool(name)
        is_cal = bool((self.calibration_data or {}).get('calibrated'))
        if enabled and tool.requires_calibration and not is_cal:
            raise ToolError('请先完成头部标定', code='calibration_required', http_status=409)
        tool.enabled = enabled
        return tool.to_admin_dict()

    def set_all_enabled(self, enabled: bool) -> List[Dict[str, Any]]:
        is_cal = bool((self.calibration_data or {}).get('calibrated'))
        for tool in self.tools.values():
            if enabled and tool.requires_calibration and not is_cal:
                tool.enabled = False
            else:
                tool.enabled = enabled
        return self.list_admin_tools()

    def get_history(self, limit: int = 50) -> List[Dict[str, Any]]:
        return list(reversed(self.history))[:limit]

    def export_tools(self, fmt: str = 'mcp') -> List[Dict[str, Any]]:
        enabled = self.list_tools(include_disabled=False)
        if fmt == 'mcp':
            return [t.to_mcp_definition() for t in enabled]
        if fmt == 'anthropic':
            return [t.to_anthropic_definition() for t in enabled]
        if fmt == 'openai':
            return [t.to_openai_definition() for t in enabled]
        raise ToolError(f'不支持的导出格式: {fmt}', code='invalid_format', http_status=400)

    def export_mcp_tools(self) -> List[Dict[str, Any]]:
        return self.export_tools('mcp')

    def export_anthropic_tools(self) -> List[Dict[str, Any]]:
        return self.export_tools('anthropic')

    async def call_tool(self, name: str, args: Dict[str, Any], *, caller: str = 'web') -> Dict[str, Any]:
        tool = self.get_tool(name)
        if not tool.enabled:
            raise ToolError(f"Tool '{name}' 当前已关闭", code='tool_disabled', http_status=403)
        if name == 'control_left_gripper':
            opening = args.get('opening_mm')
            if not isinstance(opening, (int, float)) or isinstance(opening, bool) or not (0 <= opening <= 80):
                raise ToolError('参数 opening_mm 超出范围', code='invalid_arguments', http_status=400)
        if name in self.handlers:
            receipt = await self.handlers[name](args, caller)
        else:
            receipt = {
                'call_id': f'call_{len(self.history) + 1}',
                'tool': name,
                'status': 'completed',
                'caller': caller,
                'arguments': dict(args),
                'result': {'ok': True},
            }
        self.history.append({
            'timestamp': '2026-12-22T20:00:00+08:00',
            'tool': name,
            'title': tool.title,
            'caller': caller,
            'status': receipt.get('status', 'completed'),
            'elapsed_s': 0.01,
            'arguments': dict(args),
        })
        return receipt

    def set_transfer_recorder(self, hook: Any) -> None:
        pass

    def get_head_calibration(self) -> Dict[str, Any]:
        return self.calibration_data  # type: ignore[return-value]

    async def sample_head_calibration(self) -> Dict[str, Any]:
        if self.sample_error is not None:
            raise self.sample_error
        return {
            'pose': {'serial': 'TRON2_TEST', 'pitch_deg': -50.0, 'yaw_deg': 0.0},
            'tcp': {'left': [300.0, 0.0, -390.0]},
            'image': {'width': 640, 'height': 480, 'data_base64': base64.b64encode(b'\xff\xd8\xffmock').decode()},
        }

    async def solve_head_calibration(
        self,
        *,
        points: List[Dict[str, Any]],
        pose: Dict[str, Any],
        image_width: int = 640,
        image_height: int = 480,
        default_table_z_mm: float = -393.0,
        auto_enable_tools: bool = True,
    ) -> Dict[str, Any]:
        self.last_solve_kwargs = {
            'points': points,
            'pose': pose,
            'image_width': image_width,
            'image_height': image_height,
            'default_table_z_mm': default_table_z_mm,
            'auto_enable_tools': auto_enable_tools,
        }
        if self.solve_error is not None:
            raise self.solve_error
        self.calibration_data = {
            'calibrated': True,
            'model_type': 'homography',
            'point_count': len(points),
            'rmse_px': 0.4,
            'max_error_px': 0.8,
            'default_table_z_mm': default_table_z_mm,
            'pose': pose,
            'points': points,
        }
        if auto_enable_tools:
            self.tools['pixel_to_3d'].enabled = True
        return {'calibration': self.calibration_data, 'summary': self.summary()}

    def clear_head_calibration(self) -> Dict[str, Any]:
        if self.clear_error is not None:
            raise self.clear_error
        was_calibrated = bool((self.calibration_data or {}).get('calibrated'))
        self.calibration_data = {'calibrated': False, 'points': []}
        self.tools['pixel_to_3d'].enabled = False
        return {'cleared': was_calibrated, 'summary': self.summary()}


def make_app():
    controller = MockController()
    registry = MockRegistry(controller)
    service = Tools(registry, controller)
    app = create_shell([service.module()])
    app.add_api_route('/mcp', service.rpc, methods=['POST'])
    return app, TestClient(app), service, registry, controller


def rpc(client: TestClient, method: str, params: Any = None, req_id: Any = 0) -> Dict[str, Any]:
    payload: Dict[str, Any] = {'jsonrpc': '2.0', 'method': method, 'id': req_id}
    if params is not None:
        payload['params'] = params
    return client.post('/mcp', json=payload).json()


def test_decoupling_and_static_assets():
    module_file = Path(__file__).resolve().parents[1] / 'rua' / 'modules' / 'tools' / '__init__.py'
    tree = ast.parse(module_file.read_text(encoding='utf-8'))
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            mod = node.module or ''
            assert 'robot' not in mod, f'Forbidden sibling import: {mod}'
            if node.level > 0:
                assert mod == 'core' or mod.startswith('core.'), f'Unexpected relative import: level={node.level} mod={mod}'
        elif isinstance(node, ast.Import):
            for alias in node.names:
                assert 'rua.modules' not in alias.name, f'Forbidden module import: {alias.name}'

    web_js = (module_file.parent / 'web' / 'index.js').read_text(encoding='utf-8')
    assert 'X-RUA-Control' not in web_js
    assert '授权操作端' not in web_js
    assert '只读操作端' not in web_js

    _, client, _, _, _ = make_app()
    assert client.get('/tabs/tools/index.js').status_code == 200
    assert client.get('/tabs/tools/style.css').status_code == 200
    assert client.get('/api/modules').json()['modules'] == [
        {'id': 'tools', 'label': 'MCP 工具', 'entry': '/tabs/tools/index.js'},
    ]


def test_catalog_exports_toggles_and_history():
    _, client, _, registry, _ = make_app()

    cat = client.get(ROOT).json()
    assert cat['summary']['total_tools'] == 3
    assert cat['summary']['enabled_tools'] == 2
    assert cat['kinds'] == TOOL_KIND_LABELS
    assert cat['mcp_endpoint'] == '/mcp'
    assert cat['protocol_version'] == VERSIONS[0]
    assert cat['can_edit'] is True
    assert cat['calibration'] == {'calibrated': False, 'points': []}

    # Fallback when registry returns None/empty calibration.
    registry.calibration_data = None
    assert client.get(ROOT).json()['calibration'] == {'calibrated': False, 'points': []}
    assert client.get(ROOT + '/calibration/head').json() == {'calibrated': False, 'points': []}
    registry.calibration_data = {'calibrated': False, 'points': []}

    for fmt in ('mcp', 'openai', 'anthropic'):
        res = client.get(ROOT + '/enabled', params={'format': fmt})
        assert res.status_code == 200
        data = res.json()
        assert data['format'] == fmt
        assert data['count'] == 2
        assert len(data['tools']) == 2
    assert client.get(ROOT + '/enabled', params={'format': 'unknown'}).status_code == 422

    # Patch single tool without any auth headers.
    res = client.patch(ROOT + '/annotate_image_grid', json={'enabled': False})
    assert res.status_code == 200
    assert res.json()['tool']['enabled'] is False
    assert res.json()['summary']['enabled_tools'] == 1

    # Strict bool validation rejects string "true".
    assert client.patch(ROOT + '/annotate_image_grid', json={'enabled': 'true'}).status_code == 422
    # Unknown tool -> 404.
    assert client.patch(ROOT + '/does_not_exist', json={'enabled': False}).status_code == 404
    # Calibration-required tool while uncalibrated -> 409.
    assert client.patch(ROOT + '/pixel_to_3d', json={'enabled': True}).status_code == 409

    # Toggle-all off then on.
    off = client.post(ROOT + '/toggle-all', json={'enabled': False})
    assert off.status_code == 200
    assert off.json()['summary']['enabled_tools'] == 0
    on = client.post(ROOT + '/toggle-all', json={'enabled': True})
    assert on.status_code == 200
    assert on.json()['summary']['enabled_tools'] == 2

    # Call both read-only and write tools via REST and check history limit.
    assert client.post(ROOT + '/annotate_image_grid/call', json={}).status_code == 200
    assert client.post(ROOT + '/control_left_gripper/call', json={'arguments': {'opening_mm': 25}}).status_code == 200
    hist = client.get(ROOT + '/history', params={'limit': 1}).json()['items']
    assert len(hist) == 1
    assert hist[0]['tool'] == 'control_left_gripper'
    assert hist[0]['caller'] == 'web'
    assert client.get(ROOT + '/history', params={'limit': 0}).status_code == 422
    assert client.get(ROOT + '/history', params={'limit': 101}).status_code == 422


def test_readonly_and_write_calls_motion_exclusivity():
    _, client, service, registry, controller = make_app()

    # Read-only tool succeeds even while controller is claimed by another owner.
    sentinel = object()
    controller.operator_task = sentinel  # type: ignore[assignment]
    res = client.post(ROOT + '/annotate_image_grid/call', json={})
    assert res.status_code == 200
    assert controller.claim_count == 0
    assert controller.release_count == 0

    # Write tool fails with 409 while controller is busy.
    busy = client.post(ROOT + '/control_left_gripper/call', json={'arguments': {'opening_mm': 20}})
    assert busy.status_code == 409
    assert controller.operator_task is sentinel
    assert controller.release_count == 0
    assert service.active_call is None

    # Release controller and verify write tool claims, exposes active_call, then releases.
    controller.operator_task = None
    observed: Dict[str, Any] = {}

    async def grip_handler(args, caller):
        observed['task_matches'] = service.active_call is controller.operator_task
        observed['task_present'] = controller.operator_task is not None
        observed['caller'] = caller
        return {'status': 'completed', 'arguments': args}

    registry.handlers['control_left_gripper'] = grip_handler
    ok = client.post(ROOT + '/control_left_gripper/call', json={'arguments': {'opening_mm': 30}})
    assert ok.status_code == 200
    assert observed == {'task_matches': True, 'task_present': True, 'caller': 'web'}
    assert controller.claim_count == 1
    assert controller.release_count == 1
    assert controller.operator_task is None
    assert service.active_call is None

    # Error during write tool still releases controller.
    bad = client.post(ROOT + '/control_left_gripper/call', json={'arguments': {'opening_mm': 999}})
    assert bad.status_code == 400
    assert controller.claim_count == 2
    assert controller.release_count == 2
    assert controller.operator_task is None
    assert service.active_call is None

    # Disabled tool returns 403; unknown tool returns 404.
    client.patch(ROOT + '/annotate_image_grid', json={'enabled': False})
    assert client.post(ROOT + '/annotate_image_grid/call', json={}).status_code == 403
    assert client.post(ROOT + '/no_such_tool/call', json={}).status_code == 404


def test_cancel_standalone_motion():
    app, client, service, registry, controller = make_app()

    # Idle -> 409.
    assert client.post(ROOT + '/cancel').status_code == 409

    # Another owner (not active_call) -> 409.
    controller.operator_task = object()  # type: ignore[assignment]
    assert client.post(ROOT + '/cancel').status_code == 409
    controller.operator_task = None

    # Concurrent in-flight write tool cancelled via POST /api/tools/cancel.
    async def run_concurrent_cancel():
        started = asyncio.Event()

        async def slow_gripper(args, caller):
            started.set()
            assert controller.operator_stop is not None
            await asyncio.wait_for(controller.operator_stop.wait(), timeout=2.0)
            return {'status': 'cancelled', 'arguments': args}

        registry.handlers['control_left_gripper'] = slow_gripper
        transport = httpx.ASGITransport(app=app)
        async with httpx.AsyncClient(transport=transport, base_url='http://testserver') as ac:
            call_task = asyncio.create_task(
                ac.post(ROOT + '/control_left_gripper/call', json={'arguments': {'opening_mm': 15}})
            )
            await asyncio.wait_for(started.wait(), timeout=2.0)
            assert service.active_call is not None
            assert service.active_call is controller.operator_task

            cancel_res = await ac.post(ROOT + '/cancel')
            assert cancel_res.status_code == 200
            assert cancel_res.json()['cancelled'] is True

            call_res = await call_task
            assert call_res.status_code == 200
            assert call_res.json()['status'] == 'cancelled'
            assert controller.cancel_count == 1
            assert controller.operator_task is None
            assert service.active_call is None

    asyncio.run(run_concurrent_cancel())


def test_head_calibration_delegation():
    _, client, _, registry, controller = make_app()
    path = ROOT + '/calibration/head'

    # Initial uncalibrated state.
    assert client.get(path).json() == {'calibrated': False, 'points': []}

    # Sample delegates to registry and maps ToolError.
    sample = client.get(path + '/sample')
    assert sample.status_code == 200
    sample_data = sample.json()
    assert sample_data['pose']['serial'] == 'TRON2_TEST'
    assert 'data_base64' in sample_data['image']

    registry.sample_error = ToolError('无法获取头图', code='camera_error', http_status=503)
    assert client.get(path + '/sample').status_code == 503
    registry.sample_error = None

    points = [{'px': x, 'py': y, 'base_xyz_mm': [x, y, -390]} for x in (200, 400) for y in (100, 300)]

    # Pydantic validation rejects fewer than 4 points.
    assert client.post(path + '/solve', json={'pose': sample_data['pose'], 'points': points[:3]}).status_code == 422

    # Active controller task blocks solve and delete with 409.
    controller.operator_task = object()  # type: ignore[assignment]
    assert client.post(path + '/solve', json={'pose': sample_data['pose'], 'points': points}).status_code == 409
    assert client.delete(path).status_code == 409
    controller.operator_task = None

    # Registry solve error maps cleanly to HTTP status.
    registry.solve_error = ToolError('无法求解，请检查标定点分布和数值', code='calibration_error', http_status=422)
    assert client.post(path + '/solve', json={'pose': sample_data['pose'], 'points': points}).status_code == 422
    registry.solve_error = None

    # Solve succeeds, forwards all arguments, and updates summary.
    res = client.post(
        path + '/solve',
        json={
            'pose': sample_data['pose'],
            'points': points,
            'image_width': 1280,
            'image_height': 720,
            'default_table_z_mm': -385.5,
            'auto_enable_tools': True,
        },
    )
    assert res.status_code == 200
    body = res.json()
    assert body['calibration']['calibrated'] is True
    assert body['summary']['enabled_tools'] == 3
    assert registry.last_solve_kwargs == {
        'points': points,
        'pose': sample_data['pose'],
        'image_width': 1280,
        'image_height': 720,
        'default_table_z_mm': -385.5,
        'auto_enable_tools': True,
    }
    assert client.get(path).json()['calibrated'] is True

    # Delete maps ToolError when raised, and clears calibration otherwise.
    registry.clear_error = ToolError('清理失败', code='io_error', http_status=500)
    assert client.delete(path).status_code == 500
    registry.clear_error = None

    cleared = client.delete(path)
    assert cleared.status_code == 200
    assert cleared.json()['cleared'] is True
    assert cleared.json()['summary']['enabled_tools'] == 2


def test_mcp_jsonrpc_protocol_and_calls():
    _, client, _, registry, controller = make_app()

    # Parse error, invalid request, invalid id, notification, invalid params, unknown method.
    assert client.post('/mcp', content=b'{').json()['error']['code'] == -32700
    assert client.post('/mcp', json=['not-an-object']).json()['error']['code'] == -32600
    assert client.post('/mcp', json={'jsonrpc': '1.0', 'method': 'ping', 'id': 1}).json()['error']['code'] == -32600
    assert client.post('/mcp', json={'jsonrpc': '2.0', 'method': 'notifications/initialized'}).status_code == 202
    assert client.post('/mcp', json={'jsonrpc': '2.0', 'method': 'ping', 'id': True}).json()['error']['code'] == -32600
    assert client.post('/mcp', json={'jsonrpc': '2.0', 'method': 'ping', 'id': None}).json()['error']['code'] == -32600
    assert rpc(client, 'ping', params=['bad'])['error']['code'] == -32602
    assert rpc(client, 'missing/method')['error']['code'] == -32601

    # initialize (supported version + default fallback + serverInfo).
    init_v = rpc(client, 'initialize', {'protocolVersion': '2025-03-26'}, req_id='init-1')
    assert init_v['id'] == 'init-1'
    assert init_v['result'] == {
        'protocolVersion': '2025-03-26',
        'capabilities': {'tools': {'listChanged': False}},
        'serverInfo': {'name': 'rua', 'version': '0.2.0'},
    }
    init_default = rpc(client, 'initialize', {'protocolVersion': '1999-01-01'})
    assert init_default['result']['protocolVersion'] == VERSIONS[0]

    # ping, resources/list, tools/list.
    assert rpc(client, 'ping') == {'jsonrpc': '2.0', 'id': 0, 'result': {}}
    assert rpc(client, 'resources/list')['result'] == {'resources': []}
    listed = rpc(client, 'tools/list')['result']['tools']
    assert [t['name'] for t in listed] == ['annotate_image_grid', 'control_left_gripper']

    # tools/call validation errors.
    assert rpc(client, 'tools/call', {'name': ''})['error']['code'] == -32602
    assert rpc(client, 'tools/call', {'name': 'annotate_image_grid', 'arguments': []})['error']['code'] == -32602
    assert rpc(client, 'tools/call', {'name': 'unknown_tool'})['error']['code'] == -32602
    assert rpc(client, 'tools/call', {'name': 'pixel_to_3d'})['error']['code'] == -32602
    assert rpc(client, 'tools/call', {'name': 'control_left_gripper', 'arguments': {'opening_mm': 500}})['error']['code'] == -32602

    # tools/call returning text + image content blocks without mutating original receipt.
    jpeg_b64 = base64.b64encode(b'\xff\xd8\xff\xe0mockjpeg').decode('ascii')
    cached_receipt = {
        'status': 'ok',
        'tool': 'annotate_image_grid',
        'result': {'grid': '3x3'},
        'images_preview': [{'label': 'head', 'mime_type': 'image/jpeg', 'data_b64': jpeg_b64}],
    }

    async def image_handler(args, caller):
        return cached_receipt

    registry.handlers['annotate_image_grid'] = image_handler
    img_res = rpc(client, 'tools/call', {'name': 'annotate_image_grid', 'arguments': {}})['result']
    assert img_res['isError'] is False
    assert len(img_res['content']) == 2
    assert img_res['content'][0]['type'] == 'text'
    assert 'images_preview' not in img_res['content'][0]['text']
    assert img_res['content'][1] == {'type': 'image', 'data': jpeg_b64, 'mimeType': 'image/jpeg'}
    assert 'images_preview' in cached_receipt

    # tools/call write tool succeeds without X-RUA-Control and logs caller="mcp".
    write_res = rpc(client, 'tools/call', {'name': 'control_left_gripper', 'arguments': {'opening_mm': 20}})['result']
    assert write_res['isError'] is False
    assert registry.get_history(1)[0]['caller'] == 'mcp'
    assert controller.operator_task is None

    # tools/call write contention -> JSON-RPC -32009.
    controller.operator_task = object()  # type: ignore[assignment]
    busy = rpc(client, 'tools/call', {'name': 'control_left_gripper', 'arguments': {'opening_mm': 20}})
    assert busy['error']['code'] == -32009
    controller.operator_task = None

    # Runtime ToolError (non-validation) becomes MCP isError=True content block.
    async def failing_handler(args, caller):
        raise ToolError('头部姿态与标定不匹配', code='pose_mismatch', http_status=409)

    registry.handlers['annotate_image_grid'] = failing_handler
    err_res = rpc(client, 'tools/call', {'name': 'annotate_image_grid'})['result']
    assert err_res['isError'] is True
    assert '"pose_mismatch"' in err_res['content'][0]['text']

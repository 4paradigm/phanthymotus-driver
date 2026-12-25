"""S4 decoupled tool management module and stateless MCP over HTTP."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
from typing import Any, Literal, Optional

from fastapi import APIRouter, HTTPException, Query, Request, Response
from pydantic import BaseModel, ConfigDict, Field

from ...core import (
    Module,
    RobotControllerPort,
    TOOL_KIND_LABELS,
    ToolError,
    ToolRegistryPort,
)

VERSIONS = ('2025-11-25', '2025-06-18', '2025-03-26', '2024-11-05')

__all__ = ['Calibration', 'Call', 'Pose', 'Toggle', 'Tools', 'VERSIONS']


class Toggle(BaseModel):
    enabled: bool = Field(strict=True)


class Call(BaseModel):
    arguments: dict[str, Any] = Field(default_factory=dict)


class Pose(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False)
    serial: str
    pitch_deg: float
    yaw_deg: float


class Calibration(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False)
    points: list[dict[str, Any]] = Field(min_length=4, max_length=128)
    image_width: int = Field(default=640, ge=64, le=4096)
    image_height: int = Field(default=480, ge=64, le=4096)
    default_table_z_mm: float = Field(default=-393.0, ge=-600, le=0)
    auto_enable_tools: bool = True
    pose: Pose


class Tools:
    """Admin API, Shadow DOM UI, and stateless JSON-RPC 2.0 MCP endpoint for tools."""

    def __init__(self, registry: ToolRegistryPort, controller: RobotControllerPort) -> None:
        self.registry = registry
        self.controller = controller
        self.active_call: Optional[asyncio.Task[Any]] = None

    async def invoke(self, name: str, args: dict[str, Any], caller: str) -> dict[str, Any]:
        tool = self.registry.get_tool(name)
        if not tool.modifies_robot_state:
            return await self.registry.call_tool(name, args, caller=caller)
        try:
            self.controller.claim(asyncio.Event())
        except RuntimeError as exc:
            raise HTTPException(409, '控制权已被占用') from exc
        self.active_call = asyncio.current_task()
        try:
            return await self.registry.call_tool(name, args, caller=caller)
        finally:
            self.active_call = None
            self.controller.release()

    async def rpc(self, request: Request):
        uid = None

        def error(code: int, msg: str) -> dict[str, Any]:
            return {'jsonrpc': '2.0', 'id': uid, 'error': {'code': code, 'message': msg}}

        try:
            body = await request.json()
        except (ValueError, RecursionError):
            return error(-32700, 'Parse error')

        if (
            not isinstance(body, dict)
            or body.get('jsonrpc') != '2.0'
            or not isinstance(body.get('method'), str)
        ):
            return error(-32600, 'Invalid Request')

        if 'id' not in body:
            return Response(status_code=202)
        if type(body['id']) not in (int, str):
            return error(-32600, 'Invalid id')

        uid = body['id']
        method = body['method']
        params = body.get('params', {})
        if not isinstance(params, dict):
            return error(-32602, 'Expected object params')

        if method == 'initialize':
            requested = params.get('protocolVersion')
            result: dict[str, Any] = {
                'protocolVersion': requested if requested in VERSIONS else VERSIONS[0],
                'capabilities': {'tools': {'listChanged': False}},
                'serverInfo': {'name': 'rua', 'version': '0.2.0'},
            }
        elif method == 'ping':
            result = {}
        elif method == 'resources/list':
            result = {'resources': []}
        elif method == 'tools/list':
            result = {'tools': self.registry.export_mcp_tools()}
        elif method == 'tools/call':
            name, args = params.get('name'), params.get('arguments', {})
            if not isinstance(name, str) or not name or not isinstance(args, dict):
                return error(-32602, 'Expected tool name and arguments object')
            try:
                receipt = dict(await self.invoke(name, args, 'mcp'))
            except HTTPException as exc:
                return error(-32009, str(exc.detail))
            except ToolError as exc:
                if exc.code in ('tool_not_found', 'invalid_arguments', 'tool_disabled'):
                    return error(-32602, str(exc))
                receipt = {'status': 'error', 'message': str(exc), 'code': exc.code}
            images = receipt.pop('images_preview', None) or []
            content: list[dict[str, Any]] = [
                {'type': 'text', 'text': json.dumps(receipt, ensure_ascii=False)},
            ]
            content.extend(
                {'type': 'image', 'data': img['data_b64'], 'mimeType': img['mime_type']}
                for img in images
            )
            result = {
                'content': content,
                'isError': receipt.get('status') not in ('completed', 'ok'),
            }
        else:
            return error(-32601, 'Method not found')

        return {'jsonrpc': '2.0', 'id': uid, 'result': result}

    def module(self) -> Module:
        router = APIRouter()
        reg = self.registry

        @router.get('')
        async def catalog():
            return {
                'summary': reg.summary(),
                'tools': reg.list_admin_tools(),
                'kinds': TOOL_KIND_LABELS,
                'mcp_endpoint': '/mcp',
                'protocol_version': VERSIONS[0],
                'can_edit': True,
                'calibration': reg.get_head_calibration() or {'calibrated': False, 'points': []},
            }

        @router.get('/enabled')
        async def enabled(format: Literal['mcp', 'openai', 'anthropic'] = 'mcp'):
            try:
                tools = reg.export_tools(format)
            except ToolError as exc:
                raise HTTPException(exc.http_status, str(exc)) from exc
            return {'format': format, 'count': len(tools), 'tools': tools}

        @router.post('/toggle-all')
        async def toggle_all(body: Toggle):
            try:
                return {'tools': reg.set_all_enabled(body.enabled), 'summary': reg.summary()}
            except ToolError as exc:
                raise HTTPException(exc.http_status, str(exc)) from exc

        @router.get('/history')
        async def history(limit: int = Query(50, ge=1, le=100)):
            return {'items': reg.get_history(limit)}

        @router.post('/cancel')
        async def cancel():
            if not self.active_call or self.active_call is not self.controller.operator_task:
                raise HTTPException(409, '当前没有独立工具动作')
            return await self.controller.cancel_motion()

        @router.get('/calibration/head')
        async def calibration():
            try:
                return reg.get_head_calibration() or {'calibrated': False, 'points': []}
            except ToolError as exc:
                raise HTTPException(exc.http_status, str(exc)) from exc

        @router.get('/calibration/head/sample')
        async def sample():
            try:
                return await reg.sample_head_calibration()
            except ToolError as exc:
                raise HTTPException(exc.http_status, str(exc)) from exc

        @router.post('/calibration/head/solve')
        async def solve(body: Calibration):
            if self.controller.operator_task:
                raise HTTPException(409, '当前控制任务尚未结束')
            try:
                return await reg.solve_head_calibration(
                    points=body.points,
                    pose=body.pose.model_dump(),
                    image_width=body.image_width,
                    image_height=body.image_height,
                    default_table_z_mm=body.default_table_z_mm,
                    auto_enable_tools=body.auto_enable_tools,
                )
            except ToolError as exc:
                raise HTTPException(exc.http_status, str(exc)) from exc

        @router.delete('/calibration/head')
        async def clear():
            if self.controller.operator_task:
                raise HTTPException(409, '当前控制任务尚未结束')
            try:
                return reg.clear_head_calibration()
            except ToolError as exc:
                raise HTTPException(exc.http_status, str(exc)) from exc

        @router.patch('/{name}')
        async def toggle(name: str, body: Toggle):
            try:
                return {'tool': reg.set_tool_enabled(name, body.enabled), 'summary': reg.summary()}
            except ToolError as exc:
                raise HTTPException(exc.http_status, str(exc)) from exc

        @router.post('/{name}/call')
        async def call(name: str, body: Call):
            try:
                return await self.invoke(name, body.arguments, 'web')
            except ToolError as exc:
                raise HTTPException(exc.http_status, str(exc)) from exc

        return Module('tools', 'MCP 工具', router, Path(__file__).parent / 'web')

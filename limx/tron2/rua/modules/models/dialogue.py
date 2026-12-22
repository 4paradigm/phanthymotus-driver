"""Session-scoped multi-turn model dialogue with SSE streaming and tool blocks."""

from __future__ import annotations

import asyncio
import json
import time
from typing import Any, Callable

import httpx

from .contracts import ResolvedProfile
from .providers import _endpoint, _http_error, messages, responses
from .providers.common import ProviderError, Request, check_finish, invalid

_MAX_STREAM_BYTES = 16_000_000


def responses_input(history: list[dict[str, Any]], detail: str | None) -> list[dict[str, Any]]:
    items: list[dict[str, Any]] = []

    def parts(blocks: list[dict[str, Any]]) -> list[dict[str, Any]]:
        result: list[dict[str, Any]] = []
        for b in blocks:
            if b['type'] == 'image':
                src = b['source']
                result.append({
                    'type': 'input_image',
                    'detail': detail or 'auto',
                    'image_url': f"data:{src['media_type']};base64,{src['data']}",
                })
            elif b['type'] == 'text':
                result.append({'type': 'input_text', 'text': b['text']})
        return result

    for message in history:
        raw_content = message['content']
        content_blocks = (
            [{'type': 'text', 'text': raw_content}] if isinstance(raw_content, str) else raw_content
        )
        for b in content_blocks:
            if b['type'] == 'tool_use':
                items.append({
                    'type': 'function_call',
                    'name': b['name'],
                    'call_id': b['id'],
                    'arguments': json.dumps(b['input'], ensure_ascii=False),
                })
            elif b['type'] == 'tool_result':
                out = b['content']
                items.append({
                    'type': 'function_call_output',
                    'call_id': b['tool_use_id'],
                    'output': out if isinstance(out, str) else parts(out),
                })
            elif message['role'] == 'assistant':
                if b['type'] == 'text':
                    items.append({'role': 'assistant', 'content': b['text']})
            elif rendered := parts([b]):
                items.append({'role': 'user', 'content': rendered})
    return items


def decode(data: dict[str, Any], is_messages: bool) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    usage = data.get('usage') or {}
    if data.get('error'):
        raise invalid()
    if is_messages:
        finish = data.get('stop_reason')
        check_finish(finish, ('end_turn', 'tool_use', 'stop_sequence'))
        blocks = [b for b in data['content'] if b['type'] in ('tool_use', 'text')]
        if (finish == 'tool_use') != any(b['type'] == 'tool_use' for b in blocks):
            raise invalid()
    else:
        status = data.get('status')
        details = data.get('incomplete_details')
        if isinstance(details, dict) and status == 'incomplete':
            check_finish(details.get('reason'), ())
        check_finish(status, ('completed',))
        blocks = []
        for item in data['output']:
            if item.get('status', 'completed') != 'completed':
                raise invalid()
            if item['type'] == 'function_call':
                blocks.append({
                    'type': 'tool_use',
                    'name': item['name'],
                    'id': item['call_id'],
                    'input': json.loads(item['arguments']),
                })
            elif item['type'] == 'message':
                for part in item['content']:
                    if part['type'] != 'output_text':
                        raise invalid()
                    blocks.append({'type': 'text', 'text': part['text']})
            elif item['type'] != 'reasoning':
                raise invalid()
        cached = (usage.get('input_tokens_details') or {}).get('cached_tokens', 0)
        usage = {
            'input_tokens': max(0, usage.get('input_tokens', 0) - cached),
            'output_tokens': usage.get('output_tokens', 0),
            'cache_read_input_tokens': cached,
        }
    if not blocks:
        raise invalid()
    ids: set[str] = set()
    for b in blocks:
        if b['type'] == 'tool_use':
            if not b.get('id') or b['id'] in ids or not isinstance(b['input'], dict) or not b['name']:
                raise invalid()
            ids.add(b['id'])
    return blocks, usage


async def read_stream(
    response: httpx.Response,
    emit: Callable[[str], Any] | None,
) -> dict[str, Any]:
    data: dict[str, Any] = {'content': [], 'usage': {}}
    active: dict[int, tuple[dict[str, Any], list[str]]] = {}
    size = 0
    async for line in response.aiter_lines():
        size += len(line)
        if size > _MAX_STREAM_BYTES:
            raise invalid()
        if not line.startswith('data:') or line[5:].strip() == '[DONE]':
            continue
        event = json.loads(line[5:])
        kind = event.get('type')
        if kind == 'response.completed':
            return event['response']
        if kind in ('error', 'response.failed', 'response.incomplete'):
            raise invalid()
        if kind == 'response.output_text.delta':
            if emit:
                emit(event['delta'])
        elif kind == 'message_start':
            data['usage'].update(event['message'].get('usage') or {})
        elif kind == 'content_block_start':
            active[event['index']] = (event['content_block'], [])
        elif kind == 'content_block_delta':
            block, fragments = active[event['index']]
            delta = event['delta']
            delta_type = delta['type']
            if delta_type == 'text_delta':
                block['text'] = block.get('text', '') + delta['text']
                if emit:
                    emit(delta['text'])
            elif delta_type in ('thinking_delta', 'signature_delta'):
                field = delta_type.removesuffix('_delta')
                block[field] = block.get(field, '') + delta[field]
            elif delta_type == 'input_json_delta':
                fragments.append(delta['partial_json'])
        elif kind == 'content_block_stop':
            block, fragments = active.pop(event['index'])
            raw_json = ''.join(fragments)
            if raw_json.strip():
                block['input'] = json.loads(raw_json)
            if block['type'] in ('text', 'tool_use', 'thinking', 'redacted_thinking'):
                data['content'].append(block)
        elif kind == 'message_delta':
            data.update(event['delta'])
            data['usage'].update(event.get('usage') or {})
        elif kind == 'message_stop' and not active:
            return data
    raise invalid()


class Dialogue:
    def __init__(self, uid: str, cfg: ResolvedProfile, key: str):
        self._continuation: dict[str, list[dict[str, Any]]] = {}
        self.uid = uid
        self._cfg = cfg
        self._key = key
        self.model = cfg.model
        self.protocol = cfg.protocol
        self.prefix = cfg.system_prompt or ''

    async def complete(
        self,
        system: str,
        history: list[dict[str, Any]],
        tools: list[dict[str, Any]],
        settings: dict[str, Any],
        emit: Callable[[str], Any] | None,
    ) -> tuple[list[dict[str, Any]], dict[str, Any], float]:
        cfg = self._cfg
        anthropic = cfg.protocol == 'messages'
        adapter = messages if anthropic else responses
        req = Request(
            cfg.model,
            '',
            cfg.max_tokens,
            None,
            None,
            effort=cfg.effort,
            verbosity=cfg.verbosity,
            thinking=cfg.thinking,
            budget_tokens=cfg.budget_tokens,
            system_prompt=system,
            top_k=cfg.top_k,
        )
        headers, body = adapter.encode(req, self._key)
        for field in ('service_tier', 'temperature', 'top_p'):
            value = getattr(cfg, field)
            if value is not None:
                body[field] = value
        body['stream'] = bool(settings.get('stream', False))

        if anthropic:
            # Preserve thinking/signature continuity within this session, never persisted externally.
            body['messages'] = []
            for msg in history:
                ids = [b['id'] for b in msg['content'] if isinstance(b, dict) and b.get('type') == 'tool_use']
                original = self._continuation.get(ids[0]) if ids else None
                body['messages'].append(dict(msg, content=original) if original else msg)
            if tools:
                body['tools'] = tools
                body['tool_choice'] = {'type': 'auto', 'disable_parallel_tool_use': True}
            if settings.get('prompt_caching'):
                body['system'] = [{'type': 'text', 'text': system, 'cache_control': {'type': 'ephemeral'}}]
        else:
            body['input'] = responses_input(history, cfg.image_detail)
            if tools:
                body['parallel_tool_calls'] = False
                body['tools'] = [
                    {
                        'type': 'function',
                        'name': t['name'],
                        'strict': False,
                        'description': t['description'],
                        'parameters': t['input_schema'],
                    }
                    for t in tools
                ]

        async def post() -> dict[str, Any]:
            timeout = httpx.Timeout(cfg.timeout_s, connect=min(cfg.timeout_s, 15.0))
            async with httpx.AsyncClient(
                trust_env=False,
                follow_redirects=False,
                timeout=timeout,
            ) as client:
                async with client.stream(
                    'POST',
                    _endpoint(cfg.base_url, adapter.PATH),
                    headers=headers,
                    json=body,
                ) as response:
                    if not response.is_success:
                        raise _http_error(response.status_code)
                    if 'text/event-stream' in response.headers.get('content-type', '').lower():
                        return await read_stream(response, emit)
                    raw = bytearray()
                    async for chunk in response.aiter_bytes():
                        if len(raw) + len(chunk) > _MAX_STREAM_BYTES:
                            raise invalid()
                        raw.extend(chunk)
                    return json.loads(raw)

        start = time.monotonic()
        try:
            data = await asyncio.wait_for(post(), cfg.timeout_s)
            blocks, usage = decode(data, anthropic)
            if anthropic:
                for b in blocks:
                    if b['type'] == 'tool_use':
                        self._continuation[b['id']] = data['content']
            return blocks, usage, round(time.monotonic() - start, 3)
        except ProviderError:
            raise
        except (TimeoutError, httpx.HTTPError):
            raise ProviderError('connection', '模型请求超时或连接中断') from None
        except (ValueError, KeyError, TypeError, AttributeError):
            raise invalid() from None

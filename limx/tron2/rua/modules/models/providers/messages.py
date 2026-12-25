"""Anthropic Messages wire format."""

from __future__ import annotations

from typing import Any

from .common import Request, check_finish, invalid, result, text_parts, token_count

PATH = '/v1/messages'


def encode(req: Request, key: str) -> tuple[dict[str, str], dict[str, Any]]:
    content: list[dict[str, Any]] = []
    if req.image_b64:
        content.append({
            'type': 'image',
            'source': {'type': 'base64', 'media_type': req.media_type, 'data': req.image_b64},
        })
    content.append({'type': 'text', 'text': req.prompt})
    payload: dict[str, Any] = {
        'model': req.model,
        'messages': [{'role': 'user', 'content': content}],
        'max_tokens': req.max_tokens,
        'stream': False,
    }
    if req.system_prompt is not None:
        payload['system'] = req.system_prompt
    if req.effort is not None:
        payload['output_config'] = {'effort': req.effort}
    if req.thinking is not None:
        payload['thinking'] = {'type': req.thinking}
        if req.thinking == 'enabled' and req.budget_tokens is not None:
            payload['thinking']['budget_tokens'] = req.budget_tokens
    if req.top_k is not None:
        payload['top_k'] = req.top_k
    return {'x-api-key': key, 'anthropic-version': '2023-06-01'}, payload


def decode(data: dict[str, Any]) -> dict[str, Any]:
    finish = data.get('stop_reason')
    check_finish(finish, ('end_turn', 'stop_sequence'))
    if data.get('role', 'assistant') != 'assistant':
        raise invalid()
    usage = data.get('usage')
    return result(
        text_parts(data.get('content'), 'text'),
        finish,
        usage,
        cached_tokens=token_count(usage, 'cache_read_input_tokens'),
    )

"""OpenAI Responses wire format."""

from __future__ import annotations

from typing import Any

from ..contracts import EFFORTS
from .common import Request, blocks, check_finish, invalid, result, text_parts, token_count

PATH = '/v1/responses'


def encode(req: Request, key: str) -> tuple[dict[str, str], dict[str, Any]]:
    content: list[dict[str, Any]] = [{'type': 'input_text', 'text': req.prompt}]
    if req.image_b64:
        image: dict[str, Any] = {'type': 'input_image', 'image_url': req.image_url}
        if req.image_detail is not None:
            image['detail'] = req.image_detail
        content.append(image)
    payload: dict[str, Any] = {
        'model': req.model,
        'input': [{'role': 'user', 'content': content}],
        'max_output_tokens': req.max_tokens,
        'store': False,
        'stream': False,
    }
    if req.effort is not None:
        payload['reasoning'] = {'effort': req.effort}
    if req.verbosity is not None:
        payload['text'] = {'verbosity': req.verbosity}
    if req.system_prompt is not None:
        payload['instructions'] = req.system_prompt
    return {'Authorization': f'Bearer {key}'}, payload


def decode(data: dict[str, Any]) -> dict[str, Any]:
    status = data.get('status')
    details = data.get('incomplete_details')
    if isinstance(details, dict) and status == 'incomplete':
        check_finish(details.get('reason'), ())
    check_finish(status, ('completed',))
    messages: list[str] = []
    for item in blocks(data.get('output')):
        if item.get('status', 'completed') != 'completed':
            check_finish(item.get('status'), ('completed',))
        if item.get('type') == 'reasoning':
            continue
        if item.get('type') != 'message' or item.get('role', 'assistant') != 'assistant':
            raise invalid()
        messages.append(text_parts(item.get('content'), 'output_text'))
    usage = data.get('usage')
    output = result(
        '\n'.join(messages),
        status,
        usage,
        reasoning_tokens=token_count(usage, 'output_tokens_details', 'reasoning_tokens'),
        cached_tokens=token_count(usage, 'input_tokens_details', 'cached_tokens'),
    )
    reasoning = data.get('reasoning')
    if isinstance(reasoning, dict) and reasoning.get('effort') in EFFORTS['responses']:
        output['reported_effort'] = reasoning['effort']
    return output

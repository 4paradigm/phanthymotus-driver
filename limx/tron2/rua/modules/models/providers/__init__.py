"""Stateless single-turn text/image generation transport."""

from __future__ import annotations

import asyncio
import base64
import json
import math
import time
from typing import Any

import httpx

from ..contracts import resolve_tier
from . import messages, responses
from .common import ProviderError, Request, invalid

__all__ = ['ProviderError', 'generate']

_ADAPTERS = {'responses': responses, 'messages': messages}
_MAX_RESPONSE_BYTES = 8 * 1024 * 1024


def _endpoint(base_url: str, path: str) -> str:
    try:
        url = httpx.URL(base_url.strip())
    except httpx.InvalidURL:
        raise ProviderError('invalid_url', '模型服务地址格式错误。', 400) from None
    if (
        url.scheme not in ('http', 'https')
        or not url.host
        or url.userinfo
        or url.query
        or url.fragment
    ):
        raise ProviderError('invalid_url', '请填写不含认证信息、查询参数或片段的 HTTP(S) 地址。', 400)
    prefix = url.path.rstrip('/')
    for suffix in (messages.PATH, responses.PATH, '/v1'):
        if prefix.endswith(suffix):
            prefix = prefix.removesuffix(suffix)
            break
    return str(url.copy_with(path=prefix + path, query=None, fragment=None))


def _http_error(status: int) -> ProviderError:
    # Upstream gateways may echo credentials, prompts, or images in error bodies.
    if status in (401, 403):
        return ProviderError('authentication', f'模型服务拒绝认证或授权（HTTP {status}），请检查密钥和模型权限。')
    if status in (408, 504):
        return ProviderError('timeout', f'模型服务超时（HTTP {status}）。', 504)
    if status == 429:
        return ProviderError('rate_limited', '模型服务限流或额度不足（HTTP 429）。', 429)
    if 300 <= status < 400:
        return ProviderError('redirect', '模型服务返回重定向，请直接填写最终地址。')
    if 400 <= status < 500:
        return ProviderError('request_rejected', f'模型服务拒绝请求（HTTP {status}），请检查协议、模型和输入参数。')
    return ProviderError('upstream_error', f'模型服务异常（HTTP {status}）。')


async def _post(url: str, headers: dict[str, str], body: dict[str, Any], timeout_s: float) -> dict[str, Any]:
    timeout = httpx.Timeout(timeout_s, connect=min(timeout_s, 15.0))
    async with httpx.AsyncClient(timeout=timeout, follow_redirects=False, trust_env=False) as client:
        async with client.stream('POST', url, headers=headers, json=body) as response:
            if not response.is_success:
                raise _http_error(response.status_code)
            raw = bytearray()
            async for chunk in response.aiter_bytes():
                if len(raw) + len(chunk) > _MAX_RESPONSE_BYTES:
                    raise ProviderError('oversized_response', '模型响应超过 8 MiB。')
                raw.extend(chunk)
    try:
        data = json.loads(raw)
    except (ValueError, RecursionError):
        raise invalid() from None
    if not isinstance(data, dict):
        raise invalid()
    if data.get('error') is not None or data.get('type') == 'error' or data.get('status') == 'failed':
        raise ProviderError('upstream_error', '模型服务返回错误，请检查协议、权限和模型可用性。')
    return data


async def generate(
    *,
    protocol: str,
    base_url: str,
    api_key: str,
    model: str,
    prompt: str,
    max_tokens: int,
    timeout_s: float,
    image: tuple[str, bytes] | None = None,
    temperature: float | None = None,
    top_p: float | None = None,
    effort: str | None = None,
    verbosity: str | None = None,
    thinking: str | None = None,
    budget_tokens: int | None = None,
    system_prompt: str | None = None,
    image_detail: str | None = None,
    top_k: int | None = None,
    service_tier: str | None = None,
) -> dict[str, Any]:
    """Send one request with a wall-clock deadline, returning only complete text."""
    adapter = _ADAPTERS.get(protocol)
    if adapter is None:
        raise ProviderError('unsupported_protocol', '不支持的模型协议。', 400)
    try:
        service_tier = resolve_tier(protocol, model, service_tier)
    except ValueError as exc:
        raise ProviderError('invalid_service_tier', str(exc), 400) from None
    if not api_key or not api_key.isascii() or not api_key.isprintable() or api_key != api_key.strip():
        raise ProviderError('invalid_key', '请配置有效的 API Key。', 400)
    if not math.isfinite(timeout_s) or timeout_s <= 0 or max_tokens <= 0:
        raise ProviderError('invalid_limits', '超时时间和最大输出 Token 必须为正数。', 400)
    url = _endpoint(base_url, adapter.PATH)
    mime = encoded = None
    if image is not None:
        mime, raw = image
        if mime not in ('image/png', 'image/jpeg', 'image/webp', 'image/gif') or not raw:
            raise ProviderError('invalid_image', '请提供有效的 PNG、JPEG、WebP 或 GIF 图片。', 400)
        encoded = base64.b64encode(raw).decode('ascii')
    request = Request(
        model,
        prompt,
        max_tokens,
        mime,
        encoded,
        effort=effort,
        verbosity=verbosity,
        thinking=thinking,
        budget_tokens=budget_tokens,
        system_prompt=system_prompt,
        image_detail=image_detail,
        top_k=top_k,
    )
    headers, payload = adapter.encode(request, api_key)
    if service_tier is not None:
        payload['service_tier'] = service_tier
    for field, value in (('temperature', temperature), ('top_p', top_p)):
        if value is not None:
            if not math.isfinite(value):
                raise ProviderError('invalid_sampling', '采样参数必须为有限数值。', 400)
            payload[field] = value
    started = time.monotonic()
    try:
        data = await asyncio.wait_for(_post(url, headers, payload, timeout_s), timeout=timeout_s)
    except (TimeoutError, httpx.TimeoutException):
        raise ProviderError('timeout', '模型请求超时，请稍后重试或调大超时时间。', 504) from None
    except (httpx.HTTPError, httpx.InvalidURL, UnicodeError):
        raise ProviderError('connection_error', '无法连接模型服务或读取响应，请检查网络和服务地址。') from None
    output = adapter.decode(data)
    output['text'] = output['text'].replace(api_key, '[已隐藏]')
    output['elapsed_ms'] = round((time.monotonic() - started) * 1000)
    return output

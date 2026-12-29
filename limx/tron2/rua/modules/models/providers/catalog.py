"""Read-only model catalog transport. Callers must whitelist fields before publication."""

from __future__ import annotations

import asyncio
import json
from typing import Any
from urllib.parse import quote

import httpx

from . import _endpoint, _http_error
from .common import ProviderError

_DEADLINE_S = 11
_MAX_BYTES = 2 * 1024 * 1024
_MAX_PAGES = 5
_MAX_MODELS = 1000


def _unavailable() -> ProviderError:
    return ProviderError('catalog_unavailable', '网关未提供可用的模型目录，可手动填写 Model Name。')


async def _read(client: httpx.AsyncClient, url: str, params: dict[str, Any] | None) -> dict[str, Any]:
    async with client.stream('GET', url, params=params) as response:
        if response.status_code in (404, 405, 501):
            raise _unavailable()
        if not response.is_success:
            raise _http_error(response.status_code)
        raw = bytearray()
        async for chunk in response.aiter_bytes():
            if len(raw) + len(chunk) > _MAX_BYTES:
                raise ProviderError('oversized_response', '网关返回的模型目录过大，请手动填写模型。')
            raw.extend(chunk)
    try:
        data = json.loads(raw)
    except (ValueError, RecursionError):
        raise _unavailable() from None
    if not isinstance(data, dict) or data.get('error') is not None:
        raise _unavailable()
    return data


async def _get(
    client: httpx.AsyncClient,
    url: str,
    deadline: float,
    params: dict[str, Any] | None = None,
) -> dict[str, Any]:
    try:
        remaining = deadline - asyncio.get_running_loop().time()
        if remaining <= 0:
            raise TimeoutError
        return await asyncio.wait_for(_read(client, url, params), timeout=remaining)
    except (TimeoutError, httpx.TimeoutException):
        raise ProviderError('timeout', '读取模型目录超时，请重试或手动填写模型。', 504) from None
    except (httpx.HTTPError, httpx.InvalidURL, UnicodeError):
        raise ProviderError('connection_error', '无法连接模型网关，请检查 Base URL 和网络。') from None


def _detail_path(model: str | None) -> str | None:
    # A scoped ID (e.g. vendor/model) occupies a single percent-encoded path segment.
    if (
        not model
        or len(model) > 256
        or not model.isprintable()
        or '%' in model
        or '\\' in model
        or any(part in ('', '.', '..') for part in model.split('/'))
    ):
        return None
    return quote(model, safe='')


async def _catalog(
    client: httpx.AsyncClient,
    url: str,
    model: str | None,
    deadline: float,
) -> tuple[list[dict[str, Any]], bool] | ProviderError:
    rows: dict[str, dict[str, Any]] = {}
    cursors: set[str] = set()
    partial = False
    params: dict[str, Any] | None = None
    error: ProviderError | None = None
    for page in range(_MAX_PAGES):
        try:
            data = await _get(client, url, deadline, params)
            entries = data.get('data')
            if not isinstance(entries, list):
                raise _unavailable()
        except ProviderError as exc:
            if not rows and exc.code != 'catalog_unavailable':
                return exc
            partial = True
            error = exc
            break
        for entry in entries:
            mid = entry.get('id') if isinstance(entry, dict) else None
            if not isinstance(mid, str) or not mid:
                continue
            if len(rows) == _MAX_MODELS:
                partial = True
                break
            rows[mid] = entry
        if not data.get('has_more'):
            break
        cursor = data.get('last_id')
        if (
            not isinstance(cursor, str)
            or not cursor
            or len(cursor) > 512
            or cursor in cursors
            or len(rows) >= _MAX_MODELS
            or page + 1 == _MAX_PAGES
        ):
            partial = True
            break
        cursors.add(cursor)
        params = {'after_id': cursor, 'limit': 200}

    path = _detail_path(model)
    item = rows.get(model, {}) if model else {}
    if path and (not item.get('capabilities') or not (item.get('max_tokens') or item.get('max_output_tokens'))):
        try:
            detail = await _get(client, url + '/' + path, deadline)
            if detail.get('id') == model:
                rows[model] = {**item, **{k: v for k, v in detail.items() if v is not None}}
        except ProviderError:
            pass  # A missing detail endpoint must not discard the list.
    if not rows and error:
        return error
    return list(rows.values()), partial


async def fetch_catalog(base_url: str, api_key: str, *, model: str | None = None) -> dict[str, Any]:
    """Read both auth variants from a validated gateway root under one shared deadline."""
    url = _endpoint(base_url, '/v1/models')
    deadline = asyncio.get_running_loop().time() + _DEADLINE_S
    auth = {
        'responses': {'Authorization': 'Bearer ' + api_key},
        'messages': {'x-api-key': api_key, 'anthropic-version': '2023-06-01'},
    }

    async def read(headers: dict[str, str]):
        async with httpx.AsyncClient(
            headers=headers,
            timeout=httpx.Timeout(6, connect=4),
            follow_redirects=False,
            trust_env=False,
        ) as client:
            return await _catalog(client, url, model, deadline)

    results = await asyncio.gather(*(read(headers) for headers in auth.values()))
    output: dict[str, Any] = {'partial': False}
    errors: list[ProviderError] = []
    for kind, result in zip(auth, results):
        if isinstance(result, ProviderError):
            errors.append(result)
        else:
            output[kind], truncated = result
            output['partial'] |= truncated
    if len(errors) == len(auth):
        raise next((exc for exc in errors if exc.code == 'authentication'), errors[0])
    return output

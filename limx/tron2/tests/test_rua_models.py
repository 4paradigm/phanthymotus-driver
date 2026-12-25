"""Comprehensive unit tests for the decoupled RUA models module."""

from __future__ import annotations

import asyncio
import base64
import io
import json
from pathlib import Path

import httpx
import pytest
from fastapi import FastAPI
from PIL import Image
from pydantic import ValidationError

from limx.tron2.rua.core.module import create_shell
from limx.tron2.rua.modules.models import Dialogue, ModelService, Store, install
from limx.tron2.rua.modules.models import providers
from limx.tron2.rua.modules.models.contracts import ProfileEdit, Prompt, normalize_url
from limx.tron2.rua.modules.models.providers import ProviderError, catalog as catalog_transport
from limx.tron2.rua.modules.models.store import ConfigError

API = '/api/models'
BASE = 'https://gateway.example.test/tenant-a'
KEY = 'test-secret-credential-value'
MODEL = 'vendor/vision-1'
PROFILE = {
    'name': '桌面测试模型',
    'model': MODEL,
    'protocol': 'responses',
    'base_url': BASE,
}


_ORIG_ASYNC_CLIENT = httpx.AsyncClient


class _AppClient:
    """Minimal sync ASGI client using httpx.ASGITransport (avoids Starlette httpx deprecation)."""

    def __init__(self, app: FastAPI):
        self._app = app

    def request(self, method: str, url: str, **kwargs) -> httpx.Response:
        async def _send() -> httpx.Response:
            async with _ORIG_ASYNC_CLIENT(
                transport=httpx.ASGITransport(app=self._app),
                base_url='http://testserver',
            ) as client:
                return await client.request(method, url, **kwargs)

        return asyncio.run(_send())

    def get(self, url: str, **kwargs) -> httpx.Response:
        return self.request('GET', url, **kwargs)

    def post(self, url: str, **kwargs) -> httpx.Response:
        return self.request('POST', url, **kwargs)

    def put(self, url: str, **kwargs) -> httpx.Response:
        return self.request('PUT', url, **kwargs)

    def delete(self, url: str, **kwargs) -> httpx.Response:
        return self.request('DELETE', url, **kwargs)


def mounted(directory: Path) -> _AppClient:
    return _AppClient(create_shell([install(directory)]))


def create_profile(client: _AppClient, **overrides) -> str:
    res = client.post(API, json={**PROFILE, 'api_key': KEY, **overrides})
    assert res.status_code == 200 and KEY not in res.text
    return res.json()['id']


def make_png_data_uri(size: tuple[int, int] = (8, 8)) -> str:
    buf = io.BytesIO()
    Image.new('RGB', size, 'green').save(buf, format='PNG')
    return 'data:image/png;base64,' + base64.b64encode(buf.getvalue()).decode('ascii')


@pytest.fixture(autouse=True)
def block_network(monkeypatch):
    """Fail fast if any test accidentally initiates real network I/O."""
    original = httpx.AsyncClient

    def use(handler):
        def make_client(**kwargs):
            return original(transport=httpx.MockTransport(handler), **kwargs)

        monkeypatch.setattr(httpx, 'AsyncClient', make_client)

    use(lambda request: pytest.fail(f'Unexpected outbound HTTP request: {request.method} {request.url}'))
    return use


# ---------------------------------------------------------------------------
# 1. Store CRUD, defaults, atomic persistence & legacy v4 loading
# ---------------------------------------------------------------------------


def test_fresh_store_starts_empty_with_restricted_permissions(tmp_path):
    store = Store(tmp_path)
    path = tmp_path / 'profiles.json'
    assert path.is_file()
    assert path.stat().st_mode & 0o077 == 0
    assert json.loads(path.read_text(encoding='utf-8')) == {
        'version': 4,
        'default_id': None,
        'profiles': {},
    }
    assert store.catalog() == {'default_id': None, 'profiles': []}
    with pytest.raises(ConfigError) as exc:
        store.resolve()
    assert exc.value.status == 404


def test_store_crud_defaults_and_key_protection(tmp_path):
    store = Store(tmp_path)

    # First created profile automatically becomes default_id; blank name defaults to model.
    uid1 = store.put(ProfileEdit(model=MODEL, protocol='responses', base_url=BASE, api_key=KEY))
    assert store.catalog()['default_id'] == uid1
    p1 = store.catalog()['profiles'][0]
    assert p1['name'] == MODEL and p1['configured'] is True and 'api_key' not in p1

    # Second profile does not replace default_id.
    uid2 = store.put(ProfileEdit(
        name='Claude 主力',
        model='vendor/claude-model',
        protocol='messages',
        base_url='http://127.0.0.1:8000/v1/messages',
        api_key='second-key',
    ))
    assert store.catalog()['default_id'] == uid1
    assert store.resolve(uid2)[1].base_url == 'http://127.0.0.1:8000'
    assert store.resolve(uid2)[2] == 'second-key'

    # Updating existing profile with same base_url and empty api_key reuses stored key.
    store.put(ProfileEdit(name='重命名', model=MODEL, protocol='responses', base_url=BASE), uid1)
    assert store.resolve(uid1)[1].name == '重命名'
    assert store.resolve(uid1)[2] == KEY

    # Changing base_url without supplying a new api_key must fail.
    with pytest.raises(ConfigError) as exc:
        store.put(ProfileEdit(model=MODEL, protocol='responses', base_url='https://other.example.test'), uid1)
    assert exc.value.status == 422

    # Deleting default while another profile exists must fail with 409.
    with pytest.raises(ConfigError) as exc:
        store.delete(uid1)
    assert exc.value.status == 409

    # Switch default, then delete both; deleting last clears default_id to None.
    store.set_default(uid2)
    assert store.catalog()['default_id'] == uid2
    store.delete(uid1)
    store.delete(uid2)
    assert Store(tmp_path).catalog() == {'default_id': None, 'profiles': []}
    assert (tmp_path / 'profiles.json').stat().st_mode & 0o077 == 0


def test_store_loads_existing_v4_profiles_gracefully(tmp_path):
    legacy = {
        'version': 4,
        'default_id': 'p1',
        'profiles': {
            'p1': {
                'name': 'Legacy Profile',
                'model': MODEL,
                'protocol': 'responses',
                'base_url': BASE,
                'api_key': KEY,
                'max_tokens': 4096,
                'timeout_s': 60,
                'temperature': 0.0,
                'use_seed': False,
            },
            'p2': {
                'name': 'Unconfigured',
                'model': 'vendor/other',
                'protocol': 'messages',
                'base_url': BASE,
                'api_key': '',
                'max_tokens': 2048,
                'timeout_s': 30,
            },
        },
    }
    (tmp_path / 'profiles.json').write_text(json.dumps(legacy), encoding='utf-8')
    store = Store(tmp_path)
    cat = store.catalog()
    by_id = {p['id']: p for p in cat['profiles']}
    assert cat['default_id'] == 'p1'
    assert by_id['p1']['configured'] is True and 'api_key' not in by_id['p1'] and 'use_seed' not in by_id['p1']
    assert by_id['p2']['configured'] is False
    uid, cfg, key = store.resolve()
    assert (uid, cfg.max_tokens, cfg.temperature, key) == ('p1', 4096, 0.0, KEY)
    with pytest.raises(ConfigError) as exc:
        store.resolve('p2')
    assert exc.value.status == 409


# ---------------------------------------------------------------------------
# 2. Contracts, URL normalization (including local/LAN) & required tiers
# ---------------------------------------------------------------------------


@pytest.mark.parametrize('raw,protocol,expected', [
    ('http://localhost:8000', 'responses', 'http://localhost:8000'),
    ('http://localhost:11434/v1/', 'responses', 'http://localhost:11434'),
    ('http://127.0.0.1:8080/v1/responses', 'responses', 'http://127.0.0.1:8080'),
    ('http://[::1]:9000/v1/messages/', 'messages', 'http://[::1]:9000'),
    ('http://192.168.1.50:8000/proxy/v1', 'responses', 'http://192.168.1.50:8000/proxy'),
    ('http://10.0.0.5:9000/tenant/v1/route', 'messages', 'http://10.0.0.5:9000/tenant/v1/route'),
    ('https://api.example.test/v1/responses/', 'responses', 'https://api.example.test'),
])
def test_normalize_url_accepts_public_localhost_and_lan(raw, protocol, expected):
    assert normalize_url(raw, protocol) == expected


@pytest.mark.parametrize('bad,protocol', [
    ('ftp://example.test', None),
    ('file:///etc/passwd', None),
    ('https://user:pass@example.test', None),
    ('https://example.test?key=1', None),
    ('https://example.test#frag', None),
    ('https://example.test/a/../b', None),
    ('https://example.test:0', None),
    ('https://example.test:99999', None),
    ('https://example.test/v1/messages', 'responses'),
    ('https://example.test/v1/responses', 'messages'),
])
def test_normalize_url_rejects_invalid_and_mismatched(bad, protocol):
    with pytest.raises(ValueError):
        normalize_url(bad, protocol)


@pytest.mark.parametrize('prefix,tier,wrong', [
    ('codex-fast/', 'priority', 'ultrafast'),
    ('codex-ultrafast/', 'ultrafast', 'priority'),
])
def test_codex_required_service_tier_across_all_paths(tmp_path, block_network, prefix, tier, wrong):
    client = mounted(tmp_path)
    model = prefix + 'gpt-6.3-astra'
    assert client.get(API + '/options').json()['required_tiers'][prefix] == tier

    uid = create_profile(client, model=model)
    path = tmp_path / 'profiles.json'
    assert json.loads(path.read_text(encoding='utf-8'))['profiles'][uid]['service_tier'] == tier

    url = f'{API}/{uid}'
    edit_body = {**PROFILE, 'model': model, 'service_tier': tier}
    assert client.put(url, json=edit_body).status_code == 200
    for bad_tier in (wrong, 'auto', 'default', 'flex'):
        assert client.put(url, json={**edit_body, 'service_tier': bad_tier}).status_code == 422
    assert client.put(url, json={**edit_body, 'protocol': 'messages'}).status_code == 422

    # Missing service_tier in an existing v4 file resolves automatically without rewriting disk.
    saved = json.loads(path.read_text(encoding='utf-8'))
    assert saved['profiles'][uid].pop('service_tier') == tier
    path.write_text(json.dumps(saved), encoding='utf-8')
    client = mounted(tmp_path)
    entry = next(p for p in client.get(API).json()['profiles'] if p['id'] == uid)
    assert entry['service_tier'] == tier

    sent = []

    def respond(request):
        sent.append(json.loads(request.content))
        return httpx.Response(200, json={
            'status': 'completed',
            'output': [{'type': 'message', 'content': [{'type': 'output_text', 'text': 'ok'}]}],
        })

    block_network(respond)
    assert client.post(url + '/test').status_code == 200
    assert client.post(url + '/generate', json={'prompt': 'hi'}).status_code == 200
    dlg = ModelService(Store(tmp_path)).dialogue(uid)
    history = [{'role': 'user', 'content': [{'type': 'text', 'text': 'hi'}]}]
    for stream in (False, True):
        asyncio.run(dlg.complete('', history, [], {'stream': stream}, None))
    assert len(sent) == 4
    assert all(b['model'] == model and b['service_tier'] == tier for b in sent)
    assert json.loads(path.read_text(encoding='utf-8')) == saved

    # Corrupted saved tier fails cleanly before calling upstream.
    saved['profiles'][uid]['service_tier'] = wrong
    path.write_text(json.dumps(saved), encoding='utf-8')
    assert mounted(tmp_path).post(url + '/test').status_code == 422
    assert len(sent) == 4


@pytest.mark.parametrize('options', [
    {'thinking': 'enabled'},
    {'thinking': 'enabled', 'budget_tokens': 1023},
    {'thinking': 'enabled', 'budget_tokens': 2048},
    {'thinking': 'enabled', 'budget_tokens': 1024, 'effort': 'high'},
    {'thinking': 'adaptive', 'budget_tokens': 1024},
    {'thinking': 'disabled', 'budget_tokens': 1024},
    {'thinking': 'adaptive', 'temperature': 0},
    {'top_p': 0.9, 'top_k': 5},
    {'temperature': 0.2, 'top_p': 0.8},
    {'image_detail': 'auto'},
    {'verbosity': 'low'},
    {'effort': 'minimal'},
    {'service_tier': 'flex'},
    {'protocol': 'responses', 'thinking': 'disabled'},
    {'protocol': 'responses', 'top_k': 1},
    {'protocol': 'responses', 'service_tier': 'standard_only'},
    {'protocol': 'responses', 'service_tier': 'ultrafast'},
    {'max_tokens': 256_001},
    {'timeout_s': 3601},
    {'unknown_field': 1},
])
def test_conflicting_profile_options_rejected(tmp_path, options):
    client = mounted(tmp_path)
    before = client.get(API).json()
    payload = {**PROFILE, 'api_key': KEY, 'protocol': 'messages', 'max_tokens': 2048, **options}
    res = client.post(API, json=payload)
    assert res.status_code == 422 and KEY not in res.text
    assert client.get(API).json() == before


# ---------------------------------------------------------------------------
# 3. Single-turn providers (Responses & Messages wire encoding/decoding)
# ---------------------------------------------------------------------------


@pytest.mark.parametrize('image', [None, ('image/png', b'png')])
@pytest.mark.parametrize('protocol,path,token_key,finish', [
    ('responses', '/v1/responses', 'max_output_tokens', 'completed'),
    ('messages', '/v1/messages', 'max_tokens', 'end_turn'),
])
def test_provider_single_turn_roundtrip(block_network, protocol, path, token_key, finish, image):
    def handler(request):
        assert request.method == 'POST'
        assert str(request.url) == BASE + path
        body = json.loads(request.content)
        assert body['model'] == MODEL and body['stream'] is False and body[token_key] == 678
        assert KEY not in str(body)
        usage = {'input_tokens': 18, 'output_tokens': 9}
        if protocol == 'messages':
            assert request.headers['x-api-key'] == KEY
            assert request.headers['anthropic-version'] == '2023-06-01'
            parts = body['messages'][0]['content']
            assert parts[-1] == {'type': 'text', 'text': '请看图。'}
            if image:
                assert parts[0]['source'] == {'type': 'base64', 'media_type': 'image/png', 'data': 'cG5n'}
            return httpx.Response(200, json={
                'content': [{'type': 'thinking', 'thinking': 'secret'}, {'type': 'text', 'text': '完成 ' + KEY}],
                'usage': {**usage, 'cache_read_input_tokens': 4},
                'stop_reason': finish,
            })
        assert request.headers['authorization'] == 'Bearer ' + KEY
        parts = body['input'][0]['content']
        assert parts[0] == {'type': 'input_text', 'text': '请看图。'}
        if image:
            assert parts[1] == {'type': 'input_image', 'image_url': 'data:image/png;base64,cG5n'}
        return httpx.Response(200, json={
            'status': finish,
            'reasoning': {'effort': 'medium'},
            'output': [
                {'type': 'reasoning', 'content': []},
                {'type': 'message', 'content': [{'type': 'output_text', 'text': '完成 ' + KEY}]},
            ],
            'usage': {
                **usage,
                'input_tokens_details': {'cached_tokens': 4},
                'output_tokens_details': {'reasoning_tokens': 7},
            },
        })

    block_network(handler)
    out = asyncio.run(providers.generate(
        protocol=protocol, base_url=BASE, api_key=KEY, model=MODEL,
        prompt='请看图。', max_tokens=678, timeout_s=5, image=image,
    ))
    assert KEY not in out['text'] and '[已隐藏]' in out['text']
    assert out['finish_reason'] == finish and out['elapsed_ms'] >= 0
    assert out['usage']['input_tokens'] == 18 and out['usage']['output_tokens'] == 9
    assert out['usage']['cached_tokens'] == 4
    if protocol == 'responses':
        assert out['reported_effort'] == 'medium'
        assert out['usage']['reasoning_tokens'] == 7


@pytest.mark.parametrize('protocol,data,code', [
    ('responses', {'status': 'incomplete', 'incomplete_details': {'reason': 'max_output_tokens'}}, 'truncated'),
    ('messages', {'stop_reason': 'max_tokens', 'content': [{'type': 'text', 'text': 'part'}]}, 'truncated'),
    ('messages', {'content': [{'type': 'text', 'text': 'out'}]}, 'incomplete'),
    ('responses', {'status': 'completed', 'output': [{'type': 'message', 'content': [None]}]}, 'invalid_response'),
    ('messages', {'stop_reason': 'end_turn', 'content': []}, 'empty_response'),
    ('responses', {'status': 'incomplete', 'incomplete_details': {'reason': 'content_filter'}}, 'refused'),
    ('responses', {'error': {'message': KEY}}, 'upstream_error'),
    ('responses', [], 'invalid_response'),
])
def test_provider_rejects_nonfinal_or_malformed(block_network, protocol, data, code):
    block_network(lambda request: httpx.Response(200, json=data))
    with pytest.raises(ProviderError) as exc:
        asyncio.run(providers.generate(
            protocol=protocol, base_url=BASE, api_key=KEY, model=MODEL,
            prompt='hi', max_tokens=100, timeout_s=5,
        ))
    assert exc.value.code == code and exc.value.status == 502 and KEY not in exc.value.message


@pytest.mark.parametrize('status,local_status', [(301, 502), (401, 502), (429, 429), (504, 504)])
def test_provider_http_errors_and_deadline(block_network, status, local_status):
    block_network(lambda request: httpx.Response(status, text=KEY))
    with pytest.raises(ProviderError) as exc:
        asyncio.run(providers.generate(
            protocol='responses', base_url=BASE, api_key=KEY, model=MODEL,
            prompt='hi', max_tokens=100, timeout_s=5,
        ))
    assert exc.value.status == local_status and KEY not in str(exc.value)

    async def stalled(request):
        await asyncio.sleep(2)

    block_network(stalled)
    with pytest.raises(ProviderError) as exc:
        asyncio.run(providers.generate(
            protocol='responses', base_url=BASE, api_key=KEY, model=MODEL,
            prompt='hi', max_tokens=100, timeout_s=0.02,
        ))
    assert exc.value.code == 'timeout' and exc.value.status == 504


def test_provider_invalid_metadata_and_bad_config(block_network):
    reply = {
        'status': 'completed',
        'reasoning': {'effort': 'arbitrary-echo'},
        'output': [{'type': 'message', 'content': [{'type': 'output_text', 'text': 'ok'}]}],
        'usage': {
            'input_tokens': 10,
            'output_tokens': 3,
            'output_tokens_details': {'reasoning_tokens': True},
        },
    }
    block_network(lambda request: httpx.Response(200, json=reply))
    out = asyncio.run(providers.generate(
        protocol='responses', base_url=BASE, api_key=KEY, model=MODEL,
        prompt='hi', max_tokens=100, timeout_s=5,
    ))
    assert 'reported_effort' not in out
    assert out['usage'] == {'input_tokens': 10, 'output_tokens': 3}

    block_network(lambda request: pytest.fail('must not send'))
    with pytest.raises(ProviderError) as exc:
        asyncio.run(providers.generate(
            protocol='unknown', base_url=BASE, api_key=KEY, model=MODEL,
            prompt='hi', max_tokens=100, timeout_s=5,
        ))
    assert exc.value.status == 400


# ---------------------------------------------------------------------------
# 4. Multi-turn Dialogue (SSE streaming, prompt caching, tool_use/tool_result)
# ---------------------------------------------------------------------------


def test_dialogue_responses_streaming_and_tool_roundtrip(tmp_path, block_network):
    store = Store(tmp_path)
    uid = store.put(ProfileEdit(
        name='Resp',
        model=MODEL,
        protocol='responses',
        base_url=BASE,
        api_key=KEY,
        effort='high',
        image_detail='high',
        system_prompt='前缀提示',
    ))
    dlg = ModelService(store).dialogue(uid)
    assert isinstance(dlg, Dialogue) and dlg.prefix == '前缀提示' and dlg.protocol == 'responses'

    tools = [{
        'name': 'move_arm',
        'description': 'Move robotic arm',
        'input_schema': {'type': 'object', 'properties': {'x': {'type': 'number'}}},
    }]
    history = [
        {'role': 'user', 'content': [
            {'type': 'text', 'text': '看图移动'},
            {'type': 'image', 'source': {'type': 'base64', 'media_type': 'image/png', 'data': 'cG5n'}},
        ]},
        {'role': 'assistant', 'content': [
            {'type': 'text', 'text': '准备调用'},
            {'type': 'tool_use', 'id': 'call_1', 'name': 'move_arm', 'input': {'x': 12}},
        ]},
        {'role': 'user', 'content': [
            {'type': 'tool_result', 'tool_use_id': 'call_1', 'content': [{'type': 'text', 'text': '{"ok": true}'}]},
        ]},
    ]

    sse_lines = '\n'.join([
        'event: response.output_text.delta',
        'data: ' + json.dumps({'type': 'response.output_text.delta', 'delta': '已'}),
        '',
        'event: response.output_text.delta',
        'data: ' + json.dumps({'type': 'response.output_text.delta', 'delta': '完成'}),
        '',
        'event: response.completed',
        'data: ' + json.dumps({
            'type': 'response.completed',
            'response': {
                'status': 'completed',
                'output': [
                    {'type': 'reasoning', 'summary': []},
                    {'type': 'message', 'content': [{'type': 'output_text', 'text': '已完成'}]},
                    {'type': 'function_call', 'name': 'move_arm', 'call_id': 'call_2', 'arguments': '{"x": 34}'},
                ],
                'usage': {
                    'input_tokens': 100,
                    'output_tokens': 25,
                    'input_tokens_details': {'cached_tokens': 40},
                },
            },
        }),
        'data: [DONE]',
    ])

    def handler(request):
        assert str(request.url) == BASE + '/v1/responses'
        body = json.loads(request.content)
        assert body['stream'] is True and body['parallel_tool_calls'] is False
        assert body['instructions'] == '系统提示'
        assert body['tools'] == [{
            'type': 'function',
            'name': 'move_arm',
            'strict': False,
            'description': 'Move robotic arm',
            'parameters': {'type': 'object', 'properties': {'x': {'type': 'number'}}},
        }]
        assert body['input'][1]['content'][0]['detail'] == 'high'
        assert any(item.get('type') == 'function_call' and item['call_id'] == 'call_1' for item in body['input'])
        assert any(
            item.get('type') == 'function_call_output' and item['call_id'] == 'call_1'
            for item in body['input']
        )
        return httpx.Response(
            200,
            headers={'content-type': 'text/event-stream; charset=utf-8'},
            content=sse_lines.encode('utf-8'),
        )

    block_network(handler)
    chunks: list[str] = []
    blocks, usage, elapsed = asyncio.run(
        dlg.complete('系统提示', history, tools, {'stream': True}, chunks.append)
    )
    assert ''.join(chunks) == '已完成'
    assert blocks == [
        {'type': 'text', 'text': '已完成'},
        {'type': 'tool_use', 'name': 'move_arm', 'id': 'call_2', 'input': {'x': 34}},
    ]
    assert usage == {'input_tokens': 60, 'output_tokens': 25, 'cache_read_input_tokens': 40}
    assert elapsed >= 0


def test_dialogue_messages_streaming_prompt_caching_and_thinking_continuity(tmp_path, block_network):
    store = Store(tmp_path)
    uid = store.put(ProfileEdit(
        name='Anthropic',
        model='vendor/claude-model',
        protocol='messages',
        base_url=BASE,
        api_key=KEY,
        thinking='adaptive',
        effort='high',
    ))
    dlg = ModelService(store).dialogue(uid)

    tools = [{
        'name': 'read_pose',
        'description': 'Read arm pose',
        'input_schema': {'type': 'object', 'properties': {'arm': {'type': 'string'}}},
    }]
    turn1_sse = '\n'.join([
        'data: ' + json.dumps({'type': 'message_start', 'message': {'usage': {'input_tokens': 50, 'cache_read_input_tokens': 30}}}),
        'data: ' + json.dumps({'type': 'content_block_start', 'index': 0, 'content_block': {'type': 'thinking', 'thinking': ''}}),
        'data: ' + json.dumps({'type': 'content_block_delta', 'index': 0, 'delta': {'type': 'thinking_delta', 'thinking': 'step 1'}}),
        'data: ' + json.dumps({'type': 'content_block_delta', 'index': 0, 'delta': {'type': 'signature_delta', 'signature': 'sig-abc'}}),
        'data: ' + json.dumps({'type': 'content_block_stop', 'index': 0}),
        'data: ' + json.dumps({'type': 'content_block_start', 'index': 1, 'content_block': {'type': 'text', 'text': ''}}),
        'data: ' + json.dumps({'type': 'content_block_delta', 'index': 1, 'delta': {'type': 'text_delta', 'text': '读取中'}}),
        'data: ' + json.dumps({'type': 'content_block_stop', 'index': 1}),
        'data: ' + json.dumps({'type': 'content_block_start', 'index': 2, 'content_block': {'type': 'tool_use', 'id': 'toolu_1', 'name': 'read_pose', 'input': {}}}),
        'data: ' + json.dumps({'type': 'content_block_delta', 'index': 2, 'delta': {'type': 'input_json_delta', 'partial_json': '{"arm":'}}),
        'data: ' + json.dumps({'type': 'content_block_delta', 'index': 2, 'delta': {'type': 'input_json_delta', 'partial_json': '"left"}'}}),
        'data: ' + json.dumps({'type': 'content_block_stop', 'index': 2}),
        'data: ' + json.dumps({'type': 'message_delta', 'delta': {'stop_reason': 'tool_use'}, 'usage': {'output_tokens': 14}}),
        'data: ' + json.dumps({'type': 'message_stop'}),
    ])

    seen_bodies = []

    def handler(request):
        body = json.loads(request.content)
        seen_bodies.append(body)
        if len(seen_bodies) == 1:
            assert body['system'] == [{'type': 'text', 'text': 'SYS', 'cache_control': {'type': 'ephemeral'}}]
            assert body['tool_choice'] == {'type': 'auto', 'disable_parallel_tool_use': True}
            assert body['thinking'] == {'type': 'adaptive'}
            assert body['output_config'] == {'effort': 'high'}
            return httpx.Response(200, headers={'content-type': 'text/event-stream'}, content=turn1_sse.encode('utf-8'))
        # Turn 2 must preserve the original thinking + signature blocks from turn 1.
        assistant_msg = body['messages'][1]
        assert assistant_msg['content'][0] == {'type': 'thinking', 'thinking': 'step 1', 'signature': 'sig-abc'}
        return httpx.Response(200, json={
            'stop_reason': 'end_turn',
            'content': [{'type': 'text', 'text': '左臂就绪'}],
            'usage': {'input_tokens': 60, 'output_tokens': 8},
        })

    block_network(handler)
    emitted: list[str] = []
    history = [{'role': 'user', 'content': [{'type': 'text', 'text': '读一下左臂'}]}]
    blocks, usage, _ = asyncio.run(
        dlg.complete('SYS', history, tools, {'stream': True, 'prompt_caching': True}, emitted.append)
    )
    assert emitted == ['读取中']
    # Normalized blocks omit internal thinking block.
    assert blocks == [
        {'type': 'text', 'text': '读取中'},
        {'type': 'tool_use', 'id': 'toolu_1', 'name': 'read_pose', 'input': {'arm': 'left'}},
    ]
    assert usage == {'input_tokens': 50, 'cache_read_input_tokens': 30, 'output_tokens': 14}

    # Turn 2 passes only normalized blocks in history; Dialogue restores thinking continuity.
    history.append({'role': 'assistant', 'content': blocks})
    history.append({'role': 'user', 'content': [
        {'type': 'tool_result', 'tool_use_id': 'toolu_1', 'content': [{'type': 'text', 'text': 'ok'}]},
    ]})
    blocks2, _, _ = asyncio.run(
        dlg.complete('SYS', history, tools, {'stream': False, 'prompt_caching': True}, None)
    )
    assert blocks2 == [{'type': 'text', 'text': '左臂就绪'}]


# ---------------------------------------------------------------------------
# 5. Catalog discovery transport & capabilities normalization
# ---------------------------------------------------------------------------


def test_catalog_transport_pagination_detail_and_redaction(block_network):
    def respond(request):
        bearer = 'authorization' in request.headers
        if request.url.path.endswith('/models'):
            if bearer:
                return httpx.Response(200, json={'data': [{'id': MODEL, 'owned_by': 'vendor'}]})
            if 'after_id' in request.url.params:
                return httpx.Response(200, json={'data': [{'id': 'next-model'}], 'has_more': False})
            return httpx.Response(200, json={
                'data': [{'id': MODEL, 'display_name': 'Vision'}],
                'has_more': True,
                'last_id': MODEL,
            })
        assert request.url.raw_path == b'/tenant-a/v1/models/vendor%2Fvision-1'
        return httpx.Response(200, json={'id': 'other' if bearer else MODEL, 'max_tokens': 65536})

    block_network(respond)
    data = asyncio.run(catalog_transport.fetch_catalog(BASE, KEY, model=MODEL))
    assert data['partial'] is False
    assert data['responses'] == [{'id': MODEL, 'owned_by': 'vendor'}]
    assert data['messages'] == [
        {'id': MODEL, 'display_name': 'Vision', 'max_tokens': 65536},
        {'id': 'next-model'},
    ]


@pytest.mark.parametrize('bad_model', ['.', '..', 'a/../b', '/x', 'a/%2e%2e/b', 'a\\..\\x'])
def test_catalog_skips_unsafe_detail_segments_and_stops_repeated_cursors(block_network, bad_model):
    calls = []

    def respond(request):
        calls.append(request)
        assert request.url.path == '/tenant-a/v1/models'
        return httpx.Response(200, json={'data': [{'id': MODEL}], 'has_more': True, 'last_id': MODEL})

    block_network(respond)
    out = asyncio.run(catalog_transport.fetch_catalog(BASE, KEY, model=bad_model))
    assert out['partial'] is True
    assert len(calls) == 4  # 2 auth variants x (initial page + 1 cursor repeat)


def test_dialogue_error_paths_and_prompt_validation(tmp_path, block_network):
    with pytest.raises(ValidationError):
        Prompt(prompt='   ')
    with pytest.raises(ValidationError):
        Prompt(prompt='hi', api_key=KEY)  # type: ignore[call-arg]

    service = ModelService(Store(tmp_path))
    with pytest.raises(ValueError):
        service.dialogue()

    uid = service.store.put(ProfileEdit(name='Err', model=MODEL, protocol='responses', base_url=BASE, api_key=KEY))
    dlg = service.dialogue(uid)
    history = [{'role': 'user', 'content': [{'type': 'text', 'text': 'hi'}]}]

    # Stream error event raises invalid_response.
    block_network(lambda request: httpx.Response(
        200,
        headers={'content-type': 'text/event-stream'},
        content=b'data: {"type": "response.failed"}\n',
    ))
    with pytest.raises(ProviderError) as exc:
        asyncio.run(dlg.complete('', history, [], {'stream': True}, None))
    assert exc.value.code == 'invalid_response'

    # HTTP 429 maps to rate_limited.
    block_network(lambda request: httpx.Response(429, text=KEY))
    with pytest.raises(ProviderError) as exc:
        asyncio.run(dlg.complete('', history, [], {'stream': False}, None))
    assert exc.value.code == 'rate_limited' and exc.value.status == 429

    # Connect error maps to connection.
    def broken(request):
        raise httpx.ConnectError(KEY)

    block_network(broken)
    with pytest.raises(ProviderError) as exc:
        asyncio.run(dlg.complete('', history, [], {'stream': False}, None))
    assert exc.value.code == 'connection' and KEY not in str(exc.value)


@pytest.mark.parametrize('budget,connect', [(600, 15), (5, 5)])
def test_provider_connect_timeout_cap_and_custom_path_prefix(block_network, budget, connect):
    base = 'http://10.23.1.10:9000/tenant/v1/route'

    def handler(request):
        assert str(request.url) == base + '/v1/messages'
        assert request.extensions['timeout']['connect'] == connect
        assert request.extensions['timeout']['read'] == budget
        return httpx.Response(200, json={'stop_reason': 'end_turn', 'content': [{'type': 'text', 'text': 'ok'}]})

    block_network(handler)
    out = asyncio.run(providers.generate(
        protocol='messages', base_url=base, api_key=KEY, model=MODEL,
        prompt='hi', max_tokens=100, timeout_s=budget,
    ))
    assert out['text'] == 'ok'


def test_discover_endpoint_merges_redacts_and_guards_saved_key(tmp_path, block_network):
    client = mounted(tmp_path)
    uid = create_profile(client)
    before = (tmp_path / 'profiles.json').read_bytes()

    def respond(request):
        assert str(request.url) == BASE + '/v1/models'
        if 'authorization' in request.headers:
            rows = [
                {
                    'id': MODEL,
                    'display_name': 'Vision',
                    'supported_endpoints': ['/v1/responses'],
                    'context_length': 64000,
                    'max_output_tokens': 16000,
                    'max_input_tokens': 60000,
                    'default_max_output_tokens': 4096,
                    'supported_parameters': ['temperature'],
                    'supported_reasoning_efforts': ['high', 'low', 'unknown'],
                    'default_reasoning_effort': 'low',
                },
                {'id': 'echo/' + KEY},
                {'id': 'bare', 'display_name': 'echo-' + KEY},
            ]
        else:
            rows = [
                {
                    'id': MODEL,
                    'protocol': 'anthropic-messages',
                    'max_tokens': 8192,
                    'capabilities': {
                        'image_input': {'supported': True},
                        'thinking': {'types': {'adaptive': {'supported': True}}},
                    },
                },
                {'id': 'unknown', 'context_length': -1, 'max_tokens': True},
            ]
        return httpx.Response(200, json={'data': rows})

    block_network(respond)
    res = client.post(API + '/discover', json={'base_url': BASE + '/v1/responses/', 'profile_id': uid})
    assert res.status_code == 200 and KEY not in res.text
    assert res.json() == {
        'partial': False,
        'models': [
            {
                'id': MODEL,
                'display_name': 'Vision',
                'protocols': ['responses', 'messages'],
                'context_window': 64000,
                'input_limit': 60000,
                'output_limit': 8192,
                'default_output': 4096,
                'efforts': ['low', 'high'],
                'default_effort': 'low',
                'thinking_modes': ['adaptive'],
                'vision': True,
                'sampling': True,
            },
            {'id': 'bare'},
            {'id': 'unknown'},
        ],
    }
    assert (tmp_path / 'profiles.json').read_bytes() == before

    # Changed base_url never forwards saved profile key.
    block_network(lambda request: pytest.fail('must not forward saved key'))
    for other in ('https://other.example.test/tenant-a', BASE + '/sub', BASE.replace('https:', 'http:')):
        denied = client.post(API + '/discover', json={'base_url': other, 'profile_id': uid})
        assert denied.status_code == 422 and KEY not in denied.text


# ---------------------------------------------------------------------------
# 6. FastAPI shell integration, routes, probe, image validation & hygiene
# ---------------------------------------------------------------------------


def test_shell_mount_routes_probe_and_image_roundtrip(tmp_path, block_network):
    client = mounted(tmp_path)
    assert client.get('/api/health').json()['modules'] == ['models']
    tab, = client.get('/api/modules').json()['modules']
    assert tab == {'id': 'models', 'label': '模型接入', 'entry': '/tabs/models/index.js'}
    assert client.get(tab['entry']).status_code == 200
    assert client.get('/tabs/models/store.py').status_code == 404

    with pytest.raises(ValueError, match='duplicate'):
        mod = install(tmp_path)
        create_shell([mod, mod])

    opts = client.get(API + '/options')
    assert opts.status_code == 200
    assert opts.headers['cache-control'] == 'no-store'
    assert set(opts.json()['efforts']) == {'responses', 'messages'}
    assert 'gpt-6.2-astra' in opts.json()['references']

    # Unknown IDs and empty default fail cleanly.
    assert client.post(API + '/generate', json={'prompt': 'hi'}).status_code == 404
    assert client.delete(API + '/missing').status_code == 404
    assert client.post(API + '/missing/default').status_code == 404

    uid = create_profile(
        client,
        protocol='messages',
        max_tokens=2048,
        thinking='enabled',
        budget_tokens=1024,
        system_prompt='请简明回答',
    )
    listed = client.get(API)
    assert listed.status_code == 200 and listed.headers['cache-control'] == 'no-store'
    assert KEY not in listed.text

    # Malformed image rejected before hitting upstream.
    bad_img = client.post(f'{API}/{uid}/generate', json={
        'prompt': 'color?',
        'image': 'data:image/png;base64,bm90LXBuZw==',
    })
    assert bad_img.status_code == 422 and KEY not in bad_img.text

    bodies = []

    def respond(request):
        bodies.append(json.loads(request.content))
        return httpx.Response(200, json={
            'stop_reason': 'end_turn',
            'content': [{'type': 'text', 'text': 'OK'}],
            'usage': {'input_tokens': 12, 'output_tokens': 3, 'cache_read_input_tokens': 5},
        })

    block_network(respond)
    probe_res = client.post(f'{API}/{uid}/test')
    assert probe_res.status_code == 200 and probe_res.json()['text'] == 'OK'
    gen_res = client.post(API + '/generate', json={'prompt': 'color?', 'image': make_png_data_uri()})
    assert gen_res.status_code == 200 and gen_res.json()['profile_id'] == uid
    assert gen_res.json()['usage']['cached_tokens'] == 5

    probe_body, full_body = bodies
    assert probe_body['max_tokens'] == 512 and 'system' not in probe_body and 'thinking' not in probe_body
    assert full_body['max_tokens'] == 2048 and full_body['system'] == '请简明回答'
    assert full_body['thinking'] == {'type': 'enabled', 'budget_tokens': 1024}
    assert full_body['messages'][0]['content'][0]['type'] == 'image'


def test_public_repo_hygiene():
    models_dir = Path(__file__).resolve().parents[1] / 'rua' / 'modules' / 'models'
    assert not (models_dir / 'set_key.py').exists()
    forbidden = ['nxt' + 'path', 'gateway' + '.key']
    for file in models_dir.rglob('*'):
        if file.is_file() and '__pycache__' not in file.parts:
            text = file.read_text(encoding='utf-8')
            for marker in forbidden:
                assert marker not in text, f'Forbidden reference {marker!r} found in {file}'

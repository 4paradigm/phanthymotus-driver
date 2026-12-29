"""Unit & integration tests for common/payment_grant.py and qarmbot/armcafe x-payable adaptation."""

from __future__ import annotations

import hashlib
import hmac
import json
import sys
import threading
import time
from pathlib import Path

import pytest

DRIVER_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER_ROOT))

from common.payment_grant import (
    PaymentGrantError,
    PaymentGrantVerifier,
    compute_quote_hash,
    grant_signing_bytes,
)
from common.vendor_runtime import DriverBundle
from qarmbot.armcafe.coffee_client import CoffeeApiClient
from qarmbot.armcafe.coffee_plugin import CoffeePlugin


def _sign_hmac_grant(
    *,
    hmac_key: str,
    order_id: str,
    jti: str,
    tool: str,
    quote_hash: str,
    paid_fen: int,
    currency: str = 'CNY',
    fulfill_nonce: str = 'fn_abc123',
    iat: int | None = None,
    exp: int | None = None,
) -> dict:
    now = int(time.time()) if iat is None else iat
    body = {
        'v': 1,
        'alg': 'hmac-sha256',
        'order_id': order_id,
        'jti': jti,
        'mcp_id': 'qarmbot-armcafe',
        'tool': tool,
        'quote_hash': quote_hash,
        'paid_fen': int(paid_fen),
        'currency': currency,
        'fulfill_nonce': fulfill_nonce,
        'iat': now,
        'exp': now + 300 if exp is None else exp,
    }
    mac = hmac.new(hmac_key.encode('utf-8'), grant_signing_bytes(body), hashlib.sha256).hexdigest()
    body['sig'] = 'hmac-sha256:' + mac
    return body


def _make_fake_armcafe_requester(*, otd_sequences: dict[str, list[str]] | None = None):
    calls: list[tuple[str, dict]] = []
    created_orders: list[dict] = []
    seq_map = otd_sequences or {}
    counters: dict[str, int] = {}

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        calls.append((url, dict(payload)))
        if url.endswith('/user/auth/login'):
            return {'code': 200, 'result': {'token': 'tok', 'corpUUID': 'corp_1', 'mobile': '138', 'expire': 86400}}
        if url.endswith('/armCafe/equipment/queryPage'):
            return {'code': 200, 'result': {'list': [{'id': 12, 'sn': 'CA2-001'}]}}
        if url.endswith('/armbot/equipment/material/queryList'):
            return {'code': 200, 'result': {'materialList': [
                {'materialCode': 'cup_hot_10oz', 'countWay': 30, 'cupStatus': 1},
                {'materialCode': 'bean_hoppers1', 'countWay': 30, 'cupStatus': 1},
                {'materialCode': 'milk', 'remain': 500, 'stopThreshold': 5},
            ]}}
        if url.endswith('/armbot/armCafe/makeConfig/queryList'):
            state = payload.get('state', 1)
            if state == 0:
                return {'code': 200, 'result': [
                    {'makeConfigId': 199, 'mcUUID': 'mc_off', 'goodsName': '停售摩卡', 'price': 25.0},
                ]}
            return {'code': 200, 'result': [
                {'makeConfigId': 101, 'mcUUID': 'mc_latte', 'goodsName': '拿铁', 'price': 18.0},
                {'makeConfigId': 102, 'mcUUID': 'mc_amer', 'goodsName': '美式', 'price': 12.0},
            ]}
        if url.endswith('/order/place/isBusy'):
            return {'code': 200, 'result': {'status': 200, 'message': 'ok'}}
        if url.endswith('/order/place/create'):
            created_orders.append(dict(payload))
            order_items = payload.get('items') or []
            otds = []
            idx = 1
            for it in order_items:
                for _ in range(int(it.get('count', 1) or 1)):
                    otds.append({'otdUUID': f'otd_{len(created_orders)}_{idx}'})
                    idx += 1
            return {
                'code': 200,
                'result': {
                    'orderCode': f'A0{len(created_orders)}',
                    'orderUUID': f'ord_uuid_{len(created_orders)}',
                    'items': otds,
                },
            }
        if url.endswith('/order/place/otdstatus'):
            uid = payload.get('otdUUID', '')
            seq = seq_map.get(uid, ['MAKING', 'SUCCESS'])
            pos = counters.get(uid, 0)
            counters[uid] = pos + 1
            st = seq[min(pos, len(seq) - 1)]
            return {'code': 200, 'result': {'otdUUID': uid, 'makeState': st}}
        raise AssertionError(f'unexpected url: {url}')

    return requester, calls, created_orders


# ── 1. PaymentGrantVerifier security & persistence tests ─────────────────────

def test_payment_grant_verifier_security_and_anti_replay(tmp_path):
    hmac_key = 'test_shared_hmac_secret_256bit'
    ledger = tmp_path / 'armcafe_grants.json'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=ledger)

    qhash = compute_quote_hash(
        currency='CNY',
        machine_ref='armcafe:eq:12',
        items_priced=[{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}],
        total_fen=1800,
        canonical_request={'action': 'make_batch', 'items': [{'item_key': 'item_0', 'makeConfigId': 101, 'count': 1}]},
    )

    # Valid grant passes and reserves
    grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_001', jti='jti_001', tool='coffee_maker',
        quote_hash=qhash, paid_fen=1800,
    )
    is_dup, rec = verifier.verify_and_reserve(grant, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert is_dup is False
    assert rec['order_id'] == 'ord_001'

    # Same (order_id, jti) is idempotent retry (survives restart via disk ledger)
    verifier_restarted = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=ledger)
    is_dup2, rec2 = verifier_restarted.verify_and_reserve(grant, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert is_dup2 is True
    assert rec2['jti'] == 'jti_001'

    # Reusing same jti for a DIFFERENT order_id MUST fail closed (replay attack!)
    replay_other = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_002', jti='jti_001', tool='coffee_maker',
        quote_hash=qhash, paid_fen=1800,
    )
    with pytest.raises(PaymentGrantError) as exc:
        verifier_restarted.verify_and_reserve(replay_other, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert exc.value.code == 'grant_replayed'

    # Different jti for ALREADY consumed order_id MUST fail closed!
    replay_same_ord = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_001', jti='jti_999', tool='coffee_maker',
        quote_hash=qhash, paid_fen=1800,
    )
    with pytest.raises(PaymentGrantError) as exc2:
        verifier_restarted.verify_and_reserve(replay_same_ord, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert exc2.value.code == 'grant_replayed'

    # Tampered quote_hash MUST fail closed
    with pytest.raises(PaymentGrantError) as exc3:
        verifier_restarted.verify_and_reserve(grant, tool_name='coffee_maker', expected_quote_hash='sha256:tampered')
    assert exc3.value.code == 'quote_hash_mismatch'

    # Wrong tool MUST fail closed
    with pytest.raises(PaymentGrantError) as exc4:
        verifier_restarted.verify_and_reserve(grant, tool_name='other_tool', expected_quote_hash=qhash)
    assert exc4.value.code == 'tool_mismatch'

    # Expired grant MUST fail closed
    expired = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_exp', jti='jti_exp', tool='coffee_maker',
        quote_hash=qhash, paid_fen=1800, iat=1000, exp=1100,
    )
    with pytest.raises(PaymentGrantError) as exc5:
        verifier_restarted.verify_and_reserve(expired, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert exc5.value.code == 'expired'

    # Forged signature MUST fail closed
    forged = dict(grant, order_id='ord_forged', jti='jti_forged', sig='hmac-sha256:' + '0' * 64)
    with pytest.raises(PaymentGrantError) as exc6:
        verifier_restarted.verify_and_reserve(forged, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert exc6.value.code == 'bad_signature'

    # release_unused_reservation frees 'reserved' entries (pre-dispatch retry), never 'running' entries
    g_rel = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_retry', jti='jti_retry', tool='coffee_maker',
        quote_hash=qhash, paid_fen=1800,
    )
    dup_a, _ = verifier_restarted.verify_and_reserve(g_rel, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert dup_a is False
    assert verifier_restarted.release_unused_reservation('ord_retry', 'jti_retry') is True
    # Re-reserving the released grant works cleanly
    dup_b, _ = verifier_restarted.verify_and_reserve(g_rel, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert dup_b is False
    # Once progressed to 'running', release_unused_reservation MUST refuse to release
    verifier_restarted.update_order_record('ord_retry', status='running')
    assert verifier_restarted.release_unused_reservation('ord_retry', 'jti_retry') is False


def test_payment_grant_verifier_lazy_key_reload(tmp_path, monkeypatch):
    """Driver booting before Agent Core creates grant_hmac.key picks it up lazily on first verify."""
    key_file = tmp_path / 'grant_hmac.key'
    monkeypatch.setenv('MOTUS_PAYMENT_GRANT_HMAC_KEY_FILE', str(key_file))
    verifier = PaymentGrantVerifier('armcafe', ledger_path=tmp_path / 'lazy_grants.json')
    assert verifier.configured is False

    # Agent Core later writes the key file
    secret = 'lazy_loaded_hmac_key_32bytes'
    key_file.write_text(secret + '\n', encoding='utf-8')
    assert verifier.configured is True

    qhash = compute_quote_hash(
        currency='CNY', machine_ref='armcafe:eq:12',
        items_priced=[{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}],
        total_fen=1800, canonical_request={'action': 'make', 'goods_name': '拿铁'},
    )
    grant = _sign_hmac_grant(
        hmac_key=secret, order_id='ord_lazy', jti='jti_lazy', tool='coffee_maker',
        quote_hash=qhash, paid_fen=1800,
    )
    is_dup, rec = verifier.verify_and_reserve(grant, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert is_dup is False and rec['order_id'] == 'ord_lazy'


def test_quote_hash_matches_agent_core_byte_for_byte():
    """Verify driver compute_quote_hash matches Agent Core's commerce/grant.py formula."""
    import importlib.util
    grant_py = DRIVER_ROOT.parent / 'phanthymotus' / 'agent-core' / 'src' / 'commerce' / 'grant.py'
    if not grant_py.exists():
        pytest.skip('sibling phanthymotus repo not present')
    spec = importlib.util.spec_from_file_location('_core_commerce_grant', grant_py)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    core_hash = mod.compute_quote_hash

    kwargs = dict(
        currency='CNY',
        machine_ref='armcafe:eq:12',
        items_priced=[
            {'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800},
            {'item_key': 'item_1', 'sku_id': '102', 'qty': 1, 'unit_price_fen': 1200, 'subtotal_fen': 1200},
        ],
        total_fen=3000,
        canonical_request={'action': 'make_batch', 'items': [{'item_key': 'item_0', 'makeConfigId': 101, 'count': 1}]},
    )
    assert compute_quote_hash(**kwargs) == core_hash(**kwargs)


# ── 2. ArmCafe x-payable enforcement, catalog, quote, multi-cup partial fail ─

def test_armcafe_x_payable_schema_and_double_gate(tmp_path):
    requester, calls, created_orders = _make_fake_armcafe_requester()
    hmac_key = 'armcafe_secret_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12, 'ops_password': 'ops'}}
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=requester),
        notify=lambda *a: None,
        payment_required=True,
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])

    # 1. Schema declares motus.payable/1
    tools = {t['name']: t for t in plugin.get_tools()}
    payable = tools['coffee_maker']['inputSchema'].get('x-payable')
    assert payable is not None
    assert payable['protocol'] == 'motus.payable/1'
    assert set(payable['actions']) == {'make', 'make_latte_art', 'make_batch'}
    assert payable['supports_partial_fulfill'] is True
    assert payable['require_grant'] is True

    # 2. Direct make WITHOUT _payment_grant fails closed with ZERO cloud calls
    with pytest.raises(PaymentGrantError) as no_grant:
        bundle.dispatch('coffee_maker', {'action': 'make', 'goods_name': '拿铁'})
    assert no_grant.value.code == 'missing_grant'
    assert created_orders == []

    # 3. coffee_ops.set_price fails closed under unified Agent Core pricing mode
    with pytest.raises(ValueError, match='Agent Core'):
        bundle.dispatch('coffee_ops', {'action': 'set_price', 'ops_password': 'ops', 'goods_name': '拿铁', 'price': 9.9})

    # 4. catalog reports both on-sale and off-sale items with ref_price_fen
    cat = bundle.dispatch('coffee_maker', {'action': 'catalog'})
    assert cat['ok'] is True
    by_sku = {it['sku_id']: it for it in cat['items']}
    assert by_sku['101']['available'] is True and by_sku['101']['ref_price_fen'] == 1800
    assert by_sku['199']['available'] is False

    # 5. quote validates side-effect-free and expands 2 cups into item_0 & item_1
    quote = bundle.dispatch('coffee_maker', {
        'action': 'quote',
        'target_action': 'make_batch',
        'params': {'items': [{'goodsName': '拿铁', 'count': 1}, {'goodsName': '美式', 'count': 1}]},
    })
    assert quote['ok'] is True
    assert created_orders == []  # zero side effects!
    assert [it['item_key'] for it in quote['items']] == ['item_0', 'item_1']
    assert quote['canonical_request']['action'] == 'make_batch'


def test_armcafe_multi_cup_partial_failure_polls_all_cups_and_reports_item_outcomes(tmp_path):
    """Cup 1 fails immediately (FAIL) while Cup 2 is still MAKING -> SUCCESS.

    Worker MUST NOT break early on cup 1's failure; it must poll cup 2 to SUCCESS
    and emit accurate per-cup item_outcomes + order_id + fulfill_nonce for exact partial refund.
    """
    requester, _, created_orders = _make_fake_armcafe_requester(otd_sequences={
        'otd_1_1': ['FAIL'],
        'otd_1_2': ['MAKING', 'SUCCESS'],
    })
    done = threading.Event()
    completions: list[tuple[str, str, dict]] = []

    def on_notify(action_id: str, status: str, result: dict):
        completions.append((action_id, status, result))
        done.set()

    hmac_key = 'armcafe_partial_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12, 'order_poll_interval_s': 0.05}}
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=requester),
        notify=on_notify,
        payment_required=True,
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])

    # Step 1: Quote 2 cups
    quote = bundle.dispatch('coffee_maker', {
        'action': 'quote',
        'target_action': 'make_batch',
        'params': {'items': [{'goodsName': '拿铁', 'count': 1}, {'goodsName': '美式', 'count': 1}]},
    })

    # Step 2: Core locks prices (say ¥19.00 and ¥15.00 — overriding cloud ¥18/¥12!) and signs grant
    priced_items = [
        {'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1900, 'subtotal_fen': 1900},
        {'item_key': 'item_1', 'sku_id': '102', 'qty': 1, 'unit_price_fen': 1500, 'subtotal_fen': 1500},
    ]
    qhash = compute_quote_hash(
        currency='CNY',
        machine_ref=quote['machine_ref'],
        items_priced=priced_items,
        total_fen=3400,
        canonical_request=quote['canonical_request'],
    )
    grant = _sign_hmac_grant(
        hmac_key=hmac_key,
        order_id='ord_20261230_partial1',
        jti='grt_partial1',
        tool='coffee_maker',
        quote_hash=qhash,
        paid_fen=3400,
        fulfill_nonce='fn_partial1',
    )

    make_args = {
        **quote['canonical_request'],
        '_payment_grant': grant,
        '_priced_items': priced_items,
        '_total_fen': 3400,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    }
    res = bundle.dispatch('coffee_maker', make_args)
    plugin.response_sent(res['action_id'])
    assert res['state'] == 'running'
    assert res['order_id'] == 'ord_20261230_partial1'

    # Core-locked prices (19.0 / 15.0) were passed into ArmCafe cloud create_order!
    assert len(created_orders) == 1
    sent_items = created_orders[0].get('orderItems') or created_orders[0].get('items') or []
    assert [it['price'] for it in sent_items] == [19.0, 15.0]

    # Idempotent retry with same (order_id, jti) does NOT create a second cloud order!
    retry_res = bundle.dispatch('coffee_maker', make_args)
    assert retry_res.get('idempotent_replay') is True
    assert len(created_orders) == 1

    # Wait for worker to finish polling BOTH cups
    assert done.wait(timeout=5.0), 'ACP completion not emitted'
    action_id, final_status, payload = completions[0]
    assert final_status == 'error'
    assert payload['order_id'] == 'ord_20261230_partial1'
    assert payload['fulfill_nonce'] == 'fn_partial1'
    assert payload['otd_states'] == {'otd_1_1': 'FAIL', 'otd_1_2': 'SUCCESS'}

    outcomes_by_key = {o['item_key']: o for o in payload['item_outcomes']}
    assert outcomes_by_key['item_0']['status'] == 'failed'
    assert outcomes_by_key['item_1']['status'] == 'succeeded'

    # fulfill_status secondary check matches exact partial_failed outcome!
    fstatus = bundle.dispatch('coffee_maker', {'action': 'fulfill_status', 'order_id': 'ord_20261230_partial1'})
    assert fstatus['ok'] is True
    assert fstatus['status'] == 'partial_failed'
    assert {o['item_key']: o['status'] for o in fstatus['item_outcomes']} == {
        'item_0': 'failed',
        'item_1': 'succeeded',
    }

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
    _HAS_CRYPTO,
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
    monkeypatch.setenv('MOTUS_PAYMENT_GRANT_ALG', 'hmac-sha256')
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
    assert payable['require_grant'] is True
    assert payable['menu_sku_field'] == 'makeConfigId'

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


@pytest.mark.skipif(not _HAS_CRYPTO, reason='cryptography not installed in this interpreter')
def test_payment_grant_verifier_ed25519_verify_tamper_and_replay(tmp_path, monkeypatch):
    """Production Ed25519 public-key verification: valid passes, tamper/replay fail closed."""
    import base64
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
    from cryptography.hazmat.primitives import serialization

    priv = Ed25519PrivateKey.generate()
    pub_b64 = base64.b64encode(priv.public_key().public_bytes(
        encoding=serialization.Encoding.Raw,
        format=serialization.PublicFormat.Raw,
    )).decode('ascii')
    pub_file = tmp_path / 'grant_public.key'
    pub_file.write_text(pub_b64 + '\n', encoding='utf-8')
    monkeypatch.setenv('MOTUS_PAYMENT_GRANT_PUBLIC_KEY_FILE', str(pub_file))
    monkeypatch.delenv('MOTUS_PAYMENT_GRANT_PUBLIC_KEY', raising=False)
    monkeypatch.delenv('MOTUS_PAYMENT_GRANT_HMAC_KEY', raising=False)
    monkeypatch.delenv('MOTUS_PAYMENT_GRANT_HMAC_KEY_FILE', raising=False)

    verifier = PaymentGrantVerifier(
        'armcafe',
        ledger_path=tmp_path / 'ed25519_grants.json',
    )
    assert verifier.configured is True

    qhash = compute_quote_hash(
        currency='CNY',
        machine_ref='armcafe:eq:12',
        items_priced=[{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}],
        total_fen=1800,
        canonical_request={'action': 'make_batch', 'items': [{'item_key': 'item_0', 'makeConfigId': 101, 'count': 1}]},
    )

    def _sign_ed25519(order_id: str, jti: str, *, paid_fen: int = 1800, qh: str = qhash) -> dict:
        now = int(time.time())
        body = {
            'v': 1,
            'alg': 'ed25519',
            'order_id': order_id,
            'jti': jti,
            'mcp_id': 'qarmbot-armcafe',
            'tool': 'coffee_maker',
            'quote_hash': qh,
            'paid_fen': paid_fen,
            'currency': 'CNY',
            'fulfill_nonce': 'fn_ed_01',
            'iat': now,
            'exp': now + 300,
        }
        sig_b64 = base64.b64encode(priv.sign(grant_signing_bytes(body))).decode('ascii')
        body['sig'] = 'ed25519:' + sig_b64
        return body

    # 1. Valid Ed25519 grant passes and persists
    grant = _sign_ed25519('ord_ed_1', 'jti_ed_1')
    is_dup, rec = verifier.verify_and_reserve(grant, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert is_dup is False
    assert rec['order_id'] == 'ord_ed_1'

    # 2. Tampered field after signing MUST fail closed with bad_signature
    tampered = dict(grant, order_id='ord_ed_tampered', jti='jti_ed_tampered')
    with pytest.raises(PaymentGrantError) as exc_tamper:
        verifier.verify_and_reserve(tampered, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert exc_tamper.value.code == 'bad_signature'

    # 3. Grant signed by a different Ed25519 key MUST fail closed
    other_priv = Ed25519PrivateKey.generate()
    wrong_key_grant = dict(grant, order_id='ord_ed_other', jti='jti_ed_other')
    wrong_key_grant.pop('sig', None)
    wrong_sig = base64.b64encode(other_priv.sign(grant_signing_bytes(wrong_key_grant))).decode('ascii')
    wrong_key_grant['sig'] = 'ed25519:' + wrong_sig
    with pytest.raises(PaymentGrantError) as exc_wrong:
        verifier.verify_and_reserve(wrong_key_grant, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert exc_wrong.value.code == 'bad_signature'

    # 4. Replay of same jti with different order_id MUST fail closed
    replay = _sign_ed25519('ord_ed_2', 'jti_ed_1')
    with pytest.raises(PaymentGrantError) as exc_replay:
        verifier.verify_and_reserve(replay, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert exc_replay.value.code == 'grant_replayed'


def test_armcafe_paid_pre_dispatch_returns_structured_error_codes(tmp_path):
    """Paid calls return structured PRE_DISPATCH_* error_codes and release reservation so Core can retry/refund safely."""
    busy_state = {'status': 423, 'message': 'machine brewing'}
    base_requester, _, created_orders = _make_fake_armcafe_requester()

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith('/order/place/isBusy'):
            return {'code': 200, 'result': dict(busy_state)}
        return base_requester(url, payload, headers, timeout)

    hmac_key = 'armcafe_struct_err_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12, 'order_poll_interval_s': 0.05}}
    done = threading.Event()
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=requester),
        notify=lambda *a: done.set(),
        payment_required=True,
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])

    quote = bundle.dispatch('coffee_maker', {
        'action': 'quote',
        'target_action': 'make_batch',
        'params': {'items': [{'sku_id': '101', 'qty': 1}]},
    })
    assert quote['ok'] is True
    priced = [{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}]
    qhash = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=priced, total_fen=1800, canonical_request=quote['canonical_request'],
    )
    grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_err_1', jti='jti_err_1',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    make_args = {
        **quote['canonical_request'],
        '_payment_grant': grant,
        '_priced_items': priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    }

    # 1. Machine status 423 -> structured PRE_DISPATCH_BUSY + zero cloud create_order + reservation released
    res_busy = bundle.dispatch('coffee_maker', make_args)
    assert res_busy['error_code'] == 'PRE_DISPATCH_BUSY'
    assert created_orders == []
    assert verifier.get_order_record('ord_err_1') is None

    # 2. Machine status 406 (not open / maintenance) -> structured PRE_DISPATCH_UNAVAILABLE + reservation released
    busy_state.update({'status': 406, 'message': 'maintenance'})
    res_unavail = bundle.dispatch('coffee_maker', make_args)
    assert res_unavail['error_code'] == 'PRE_DISPATCH_UNAVAILABLE'
    assert created_orders == []
    assert verifier.get_order_record('ord_err_1') is None

    # 3. Invalid item in paid make_batch (while machine idle) -> structured PRE_DISPATCH_REJECTED
    busy_state.update({'status': 200, 'message': 'ok'})
    bad_req = {'action': 'make_batch', 'items': [{'item_key': 'item_0', 'makeConfigId': 99999, 'count': 1}]}
    bad_priced = [{'item_key': 'item_0', 'sku_id': '99999', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}]
    bad_qhash = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=bad_priced, total_fen=1800, canonical_request=bad_req,
    )
    bad_grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_err_2', jti='jti_err_2',
        tool='coffee_maker', quote_hash=bad_qhash, paid_fen=1800,
    )
    res_rej = bundle.dispatch('coffee_maker', {
        **bad_req,
        '_payment_grant': bad_grant,
        '_priced_items': bad_priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert res_rej['error_code'] == 'PRE_DISPATCH_REJECTED'
    assert created_orders == []
    assert verifier.get_order_record('ord_err_2') is None

    # 4. Once machine returns status 200, the SAME grant retries cleanly and starts brewing!
    res_ok = bundle.dispatch('coffee_maker', make_args)
    assert res_ok['state'] == 'running'
    plugin.response_sent(res_ok['action_id'])
    assert len(created_orders) == 1
    assert done.wait(timeout=5.0)


def test_armcafe_quote_honours_qty_for_total_cups_and_cap(tmp_path):
    """Generic items:[{sku_id, qty}] honours qty in both cup validation and total_cups reporting."""
    requester, _, created_orders = _make_fake_armcafe_requester()
    hmac_key = 'armcafe_qty_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12, 'max_cups_per_order': 10}}
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=requester),
        notify=lambda *a: None,
        payment_required=True,
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])

    # 1. qty=5 expands to 5 items AND reports total_cups=5
    q5 = bundle.dispatch('coffee_maker', {
        'action': 'quote',
        'target_action': 'make_batch',
        'params': {'items': [{'sku_id': '101', 'qty': 5}]},
    })
    assert q5['ok'] is True
    assert q5['total_cups'] == 5
    assert [it['item_key'] for it in q5['items']] == [f'item_{i}' for i in range(5)]
    assert created_orders == []

    # 2. qty=11 exceeds max_cups_per_order=10 and MUST raise ValueError
    with pytest.raises(ValueError, match='within \\[1, 10\\]'):
        bundle.dispatch('coffee_maker', {
            'action': 'quote',
            'target_action': 'make_batch',
            'params': {'items': [{'sku_id': '101', 'qty': 11}]},
        })

    # 3. Sum across entries exceeding cap (6 + 5 = 11) MUST also raise ValueError
    with pytest.raises(ValueError, match='total cups'):
        bundle.dispatch('coffee_maker', {
            'action': 'quote',
            'target_action': 'make_batch',
            'params': {'items': [{'sku_id': '101', 'qty': 6}, {'sku_id': '102', 'qty': 5}]},
        })


def test_armcafe_fulfill_status_never_strands_reserved_or_failed_create_order(tmp_path):
    """Reserved entry without cloud order reports not_found; failed create_order reports ambiguous (never running)."""
    base_requester, _, _ = _make_fake_armcafe_requester()

    def failing_create_requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith('/order/place/create'):
            raise RuntimeError('cloud network timeout mid-create_order')
        return base_requester(url, payload, headers, timeout)

    hmac_key = 'armcafe_ambig_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12}}
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=failing_create_requester),
        notify=lambda *a: None,
        payment_required=True,
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])

    # 1. Crash BEFORE create_order leaves ledger in 'reserved' with no cloud IDs -> fulfill_status='not_found'
    qhash_res = compute_quote_hash(
        currency='CNY', machine_ref='armcafe:eq:12',
        items_priced=[{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}],
        total_fen=1800, canonical_request={'action': 'make_batch', 'items': [{'item_key': 'item_0', 'makeConfigId': 101, 'count': 1}]},
    )
    g_res = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_crashed_reserved', jti='jti_crashed_reserved',
        tool='coffee_maker', quote_hash=qhash_res, paid_fen=1800,
    )
    verifier.verify_and_reserve(g_res, tool_name='coffee_maker', expected_quote_hash=qhash_res)
    fs_res = bundle.dispatch('coffee_maker', {'action': 'fulfill_status', 'order_id': 'ord_crashed_reserved'})
    assert fs_res['ok'] is True
    assert fs_res['status'] == 'not_found'

    # 2. Exception DURING create_order leaves ledger in 'dispatching' with no cloud IDs -> fulfill_status='ambiguous'
    quote = bundle.dispatch('coffee_maker', {
        'action': 'quote',
        'target_action': 'make_batch',
        'params': {'items': [{'sku_id': '101', 'qty': 1}]},
    })
    priced = [{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}]
    qhash2 = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=priced, total_fen=1800, canonical_request=quote['canonical_request'],
    )
    g2 = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_failed_create', jti='jti_failed_create',
        tool='coffee_maker', quote_hash=qhash2, paid_fen=1800,
    )
    with pytest.raises(RuntimeError, match='cloud network timeout'):
        bundle.dispatch('coffee_maker', {
            **quote['canonical_request'],
            '_payment_grant': g2,
            '_priced_items': priced,
            '_total_fen': 1800,
            '_currency': 'CNY',
            '_machine_ref': quote['machine_ref'],
        })
    fs_ambig = bundle.dispatch('coffee_maker', {'action': 'fulfill_status', 'order_id': 'ord_failed_create'})
    assert fs_ambig['ok'] is True
    assert fs_ambig['status'] == 'ambiguous'


def test_armcafe_defaults_payment_required_true_and_in_flight_fulfill_status_is_running(tmp_path, monkeypatch):
    """CoffeePlugin defaults fail-closed (payment_required=True) and mid-flight _start_make never reports not_found."""
    monkeypatch.delenv('ARMCAFE_PAYMENT_REQUIRED', raising=False)
    entered_is_busy = threading.Event()
    release_is_busy = threading.Event()
    base_requester, _, created_orders = _make_fake_armcafe_requester()

    def slow_busy_requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith('/order/place/isBusy'):
            entered_is_busy.set()
            assert release_is_busy.wait(timeout=5.0)
        return base_requester(url, payload, headers, timeout)

    hmac_key = 'armcafe_inflight_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12, 'order_poll_interval_s': 0.05}}
    done = threading.Event()
    # Note: payment_required omitted AND env unset -> MUST default True (Fail-Closed)!
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=slow_busy_requester),
        notify=lambda *a: done.set(),
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])

    # 1. Fail-closed default blocks direct ungranted make with zero cloud calls
    with pytest.raises(PaymentGrantError) as no_grant:
        bundle.dispatch('coffee_maker', {'action': 'make', 'goods_name': '拿铁'})
    assert no_grant.value.code == 'missing_grant'
    assert created_orders == []

    # 2. Prepare valid paid make call and pause it mid-flight inside is_busy (before create_order!)
    req = {'action': 'make_batch', 'items': [{'item_key': 'item_0', 'makeConfigId': 101, 'count': 1}]}
    priced = [{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}]
    qhash = compute_quote_hash(
        currency='CNY', machine_ref='armcafe:eq:12',
        items_priced=priced, total_fen=1800, canonical_request=req,
    )
    grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_inflight_1', jti='jti_inflight_1',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    make_res: dict = {}

    def _run_make():
        make_res['out'] = bundle.dispatch('coffee_maker', {
            **req,
            '_payment_grant': grant,
            '_priced_items': priced,
            '_total_fen': 1800,
            '_currency': 'CNY',
            '_machine_ref': 'armcafe:eq:12',
        })

    t = threading.Thread(target=_run_make, daemon=True)
    t.start()
    assert entered_is_busy.wait(timeout=5.0), 'driver did not reach is_busy window'

    # While _start_make is mid-flight in is_busy (ledger still 'reserved', _active_order still None),
    # fulfill_status MUST return 'running' — NEVER 'not_found'!
    fs_mid = bundle.dispatch('coffee_maker', {'action': 'fulfill_status', 'order_id': 'ord_inflight_1'})
    assert fs_mid['ok'] is True
    assert fs_mid['status'] == 'running'

    # Unblock and let brew finish cleanly
    release_is_busy.set()
    t.join(timeout=5.0)
    assert make_res['out']['state'] == 'running'
    plugin.response_sent(make_res['out']['action_id'])
    assert done.wait(timeout=5.0)


def test_corrupt_ledger_fails_closed_and_never_overwrites(tmp_path):
    """Corrupt anti-replay ledger refuses paid dispatch (ledger_corrupt) and preserves the file intact."""
    ledger = tmp_path / 'corrupt_grants.json'
    corrupt_content = '{"orders": {"ord_1": BROKEN_TRUNCATED_JSON'
    ledger.write_text(corrupt_content, encoding='utf-8')

    hmac_key = 'corrupt_test_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=ledger)
    qhash = compute_quote_hash(
        currency='CNY', machine_ref='armcafe:eq:12',
        items_priced=[{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}],
        total_fen=1800, canonical_request={'action': 'make_batch', 'items': [{'item_key': 'item_0', 'makeConfigId': 101, 'count': 1}]},
    )
    grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_after_corrupt', jti='jti_after_corrupt',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    with pytest.raises(PaymentGrantError) as exc:
        verifier.verify_and_reserve(grant, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert exc.value.code == 'ledger_corrupt'
    # Original corrupt file MUST NOT be silently overwritten!
    assert ledger.read_text(encoding='utf-8') == corrupt_content


def test_quote_binds_concrete_equipment_id_into_canonical_request(tmp_path):
    """Quote with explicit equipment_id embeds concrete equipment_id in canonical_request and brews on that machine."""
    requester, _, created_orders = _make_fake_armcafe_requester()
    hmac_key = 'armcafe_eq_bind_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12, 'order_poll_interval_s': 0.05}}
    done = threading.Event()
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=requester),
        notify=lambda *a: done.set(),
        payment_required=True,
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])

    quote = bundle.dispatch('coffee_maker', {
        'action': 'quote',
        'target_action': 'make_batch',
        'params': {'equipment_id': 77, 'items': [{'sku_id': '101', 'qty': 1}]},
    })
    assert quote['ok'] is True
    assert quote['machine_ref'] == 'armcafe:eq:77'
    assert quote['canonical_request']['equipment_id'] == 77

    priced = [{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}]
    qhash = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=priced, total_fen=1800, canonical_request=quote['canonical_request'],
    )
    grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_eq77', jti='jti_eq77',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    res = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': grant,
        '_priced_items': priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert res['state'] == 'running'
    plugin.response_sent(res['action_id'])
    assert len(created_orders) == 1
    assert created_orders[0]['equipmentId'] == 77
    assert done.wait(timeout=5.0)


def test_env_typo_fails_closed_missing_locked_price_rejected_and_ledger_write_rolls_back(tmp_path, monkeypatch):
    """Unrecognised ARMCAFE_PAYMENT_REQUIRED fails closed, missing locked price rejects, ledger OSError rolls back."""
    requester, _, created_orders = _make_fake_armcafe_requester()
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12}}

    # 1. Typo like ARMCAFE_PAYMENT_REQUIRED=ture MUST fail closed (True), NEVER open!
    for val, expected in (('ture', True), ('required', True), ('on', True), ('0', False), ('false', False)):
        monkeypatch.setenv('ARMCAFE_PAYMENT_REQUIRED', val)
        p = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester), notify=lambda *a: None)
        assert p._payment_required is expected, f'unexpected result for {val!r}'

    # 2. Paid call whose item_key is missing from _priced_items MUST fail pre-dispatch (PRE_DISPATCH_REJECTED)
    hmac_key = 'armcafe_lock_price_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    plugin = CoffeePlugin(
        cfg, client=CoffeeApiClient(cfg, requester=requester), notify=lambda *a: None,
        payment_required=True, grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])
    req = {'action': 'make_batch', 'items': [{'item_key': 'item_missing', 'makeConfigId': 101, 'count': 1}]}
    priced = [{'item_key': 'item_other', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}]
    qhash = compute_quote_hash(
        currency='CNY', machine_ref='armcafe:eq:12',
        items_priced=priced, total_fen=1800, canonical_request=req,
    )
    grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_miss_price', jti='jti_miss_price',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    res = bundle.dispatch('coffee_maker', {
        **req, '_payment_grant': grant, '_priced_items': priced,
        '_total_fen': 1800, '_currency': 'CNY', '_machine_ref': 'armcafe:eq:12',
    })
    assert res['error_code'] == 'PRE_DISPATCH_REJECTED'
    assert created_orders == []

    # 3. Failed ledger persist (OSError) rolls back in-memory reservation and raises ledger_write_failed
    def boom_save():
        raise OSError('No space left on device')

    monkeypatch.setattr(verifier, '_save_ledger_locked', boom_save)
    grant2 = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_disk_full', jti='jti_disk_full',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    with pytest.raises(PaymentGrantError) as exc:
        verifier.verify_and_reserve(grant2, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert exc.value.code == 'ledger_write_failed'
    assert verifier.get_order_record('ord_disk_full') is None
    assert 'jti_disk_full' not in verifier._ledger['jtis']


def test_expired_grant_returns_pre_dispatch_rejected_and_worker_finally_survives_ledger_error(tmp_path, monkeypatch):
    """Expired grant via bundle.dispatch returns PRE_DISPATCH_REJECTED; worker finally ledger failure never wedges card."""
    requester, _, created_orders = _make_fake_armcafe_requester()
    hmac_key = 'armcafe_wedge_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12, 'order_poll_interval_s': 0.05}}
    completions: list[tuple[str, str, dict]] = []
    done = threading.Event()
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=requester),
        notify=lambda aid, st, res: (completions.append((aid, st, res)), done.set()),
        payment_required=True,
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])

    quote = bundle.dispatch('coffee_maker', {
        'action': 'quote',
        'target_action': 'make_batch',
        'params': {'items': [{'sku_id': '101', 'qty': 1}]},
    })
    priced = [{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}]
    qhash = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=priced, total_fen=1800, canonical_request=quote['canonical_request'],
    )

    # 1. Expired _payment_grant via full DriverBundle.dispatch -> structured PRE_DISPATCH_REJECTED
    expired_grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_exp_bundle', jti='jti_exp_bundle',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800, iat=1000, exp=1100,
    )
    res_exp = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': expired_grant,
        '_priced_items': priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert res_exp['error_code'] == 'PRE_DISPATCH_REJECTED'
    assert res_exp['grant_error_code'] == 'expired'
    assert created_orders == []

    # 2. Valid grant starts brewing, then ledger update_order_record raises OSError inside worker finally:
    # card MUST still clear _order_in_progress/_active_order and emit ACP completion!
    valid_grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_survive_err', jti='jti_survive_err',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    res_ok = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': valid_grant,
        '_priced_items': priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert res_ok['state'] == 'running'

    def failing_update(*args, **kwargs):
        raise OSError('read-only filesystem')

    monkeypatch.setattr(verifier, 'update_order_record', failing_update)
    plugin.response_sent(res_ok['action_id'])
    assert done.wait(timeout=5.0), 'ACP completion was dropped after ledger write failure!'
    assert completions[0][1] == 'completed'
    assert plugin._order_in_progress is False
    assert plugin._active_order is None


def test_release_unused_reservation_failure_never_wedges_order_in_progress(tmp_path, monkeypatch):
    """Ledger write failures during release_unused_reservation must never wedge _order_in_progress."""
    machine_state = {'busy_code': 423}
    requester_base, _, _ = _make_fake_armcafe_requester()

    def toggling_requester(url, payload, headers, timeout_s):
        if '/isBusy' in url:
            return {'code': 200, 'result': {'status': machine_state['busy_code'], 'message': 'busy'}}
        return requester_base(url, payload, headers, timeout_s)

    hmac_key = 'armcafe_release_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12, 'order_poll_interval_s': 0.05}}
    done = threading.Event()
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=toggling_requester),
        notify=lambda *a: done.set(),
        payment_required=True,
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])

    quote = bundle.dispatch('coffee_maker', {
        'action': 'quote',
        'target_action': 'make_batch',
        'params': {'items': [{'sku_id': '101', 'qty': 1}]},
    })
    priced = [{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}]
    qhash = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=priced, total_fen=1800, canonical_request=quote['canonical_request'],
    )

    def failing_release(*args, **kwargs):
        raise OSError('disk full on grants mount')

    monkeypatch.setattr(verifier, 'release_unused_reservation', failing_release)

    # 1. Machine busy (423) + release_unused_reservation OSError -> returns PRE_DISPATCH_BUSY and clears flag
    g1 = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_rel_busy', jti='jti_rel_busy',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    res_busy = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': g1,
        '_priced_items': priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert res_busy['error_code'] == 'PRE_DISPATCH_BUSY'
    assert plugin._order_in_progress is False
    assert plugin._in_flight_commerce_order_id is None

    # 2. ValueError in _resolve_order_items (missing locked price) + release_unused_reservation OSError -> clears flag
    machine_state['busy_code'] = 200
    bad_priced = [{'item_key': 'item_other', 'sku_id': '999', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}]
    qhash_bad = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=bad_priced, total_fen=1800, canonical_request=quote['canonical_request'],
    )
    g2 = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_rel_val', jti='jti_rel_val',
        tool='coffee_maker', quote_hash=qhash_bad, paid_fen=1800,
    )
    res_rej = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': g2,
        '_priced_items': bad_priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert res_rej['error_code'] == 'PRE_DISPATCH_REJECTED'
    assert plugin._order_in_progress is False

    # 3. Subsequent valid order MUST NOT be wedged as busy!
    g3 = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_rel_ok', jti='jti_rel_ok',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    res_ok = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': g3,
        '_priced_items': priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert res_ok['state'] == 'running'
    plugin.response_sent(res_ok['action_id'])
    assert done.wait(timeout=5.0)
    assert plugin._order_in_progress is False


def test_golden_quote_hash_couponed_external_oms_and_fulfill_status_survives_ledger_error(tmp_path, monkeypatch):
    """Pin golden quote_hash matching Agent Core, couponed external-OMS orders (paid_fen < sum(subtotal_fen)),
    fulfill_status surviving ledger OSError, and makeConfigId menu normalization."""
    # 1. Golden cross-repo compute_quote_hash vector (byte-identical to phanthymotus Core test)
    golden = compute_quote_hash(
        currency='CNY',
        machine_ref='armcafe:eq:12',
        items_priced=[
            {'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800},
            {'item_key': 'item_1', 'sku_id': '102', 'qty': 1, 'unit_price_fen': 2000, 'subtotal_fen': 2000},
        ],
        total_fen=3800,
        canonical_request={
            'action': 'make_batch', 'equipment_id': 12,
            'items': [
                {'item_key': 'item_0', 'makeConfigId': 101, 'count': 1},
                {'item_key': 'item_1', 'makeConfigId': 102, 'count': 1},
            ],
        },
    )
    assert golden == 'sha256:59e5790b7943d6e2e0b9d0fc6f2f6b0e1ec3f28a6a748143b647ef6390f6629c'

    requester, _, created_orders = _make_fake_armcafe_requester()
    hmac_key = 'armcafe_coupon_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12, 'order_poll_interval_s': 0.05}}
    done = threading.Event()
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=requester),
        notify=lambda *a: done.set(),
        payment_required=True,
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])

    # 2. _menu_with_prices normalizes makeConfigId from fallback id when makeConfigId is absent
    decorated = plugin._menu_with_prices([{'id': 205, 'goodsName': '冷萃', 'price': 22.0}])
    assert decorated[0]['makeConfigId'] == 205

    # 3. Couponed external-OMS order using the EXACT 5-key _priced_items payload Core's
    # FulfillmentDispatcher sends (no allocated_paid_fen key): subtotal 1800+1200=3000, paid 2500 -> MUST brew!
    quote = bundle.dispatch('coffee_maker', {
        'action': 'quote',
        'target_action': 'make_batch',
        'params': {'items': [{'sku_id': '101', 'qty': 1}, {'sku_id': '102', 'qty': 1}]},
    })
    coupon_priced = [
        {'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800},
        {'item_key': 'item_1', 'sku_id': '102', 'qty': 1, 'unit_price_fen': 1200, 'subtotal_fen': 1200},
    ]
    qhash_coupon = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=coupon_priced, total_fen=2500, canonical_request=quote['canonical_request'],
    )
    # Tampered total_fen (2499 != signed quote_hash total_fen=2500) still rejected
    bad_grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_coupon_bad', jti='jti_coupon_bad',
        tool='coffee_maker', quote_hash=qhash_coupon, paid_fen=2499,
    )
    res_bad = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': bad_grant,
        '_priced_items': coupon_priced,
        '_total_fen': 2499,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert res_bad['error_code'] == 'PRE_DISPATCH_REJECTED'
    assert res_bad['grant_error_code'] == 'quote_hash_mismatch'

    # Malformed _priced_items (subtotal_fen != unit_price_fen * qty) is rejected Fail-Closed
    bad_priced = [
        {'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 9999},
    ]
    qhash_bad_item = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=bad_priced, total_fen=1800, canonical_request=quote['canonical_request'],
    )
    bad_item_grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_bad_item', jti='jti_bad_item',
        tool='coffee_maker', quote_hash=qhash_bad_item, paid_fen=1800,
    )
    res_bad_item = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': bad_item_grant,
        '_priced_items': bad_priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert res_bad_item['error_code'] == 'PRE_DISPATCH_REJECTED'
    assert res_bad_item['grant_error_code'] == 'invalid_format'

    # Valid couponed external-OMS grant passes and brews!
    ok_grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_coupon_ok', jti='jti_coupon_ok',
        tool='coffee_maker', quote_hash=qhash_coupon, paid_fen=2500,
    )
    res_ok = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': ok_grant,
        '_priced_items': coupon_priced,
        '_total_fen': 2500,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert res_ok['state'] == 'running'
    assert len(created_orders) == 1

    # 4. fulfill_status survives ledger update_order_record OSError and still returns live status!
    def failing_update(*args, **kwargs):
        raise OSError('grants filesystem read-only')

    monkeypatch.setattr(verifier, 'update_order_record', failing_update)
    st = bundle.dispatch('coffee_maker', {'action': 'fulfill_status', 'order_id': 'ord_coupon_ok'})
    assert st['ok'] is True
    assert st['order_id'] == 'ord_coupon_ok'
    assert st['status'] in ('running', 'completed', 'succeeded')

    plugin.response_sent(res_ok['action_id'])
    assert done.wait(timeout=5.0)


def test_ram_only_ledger_warning_and_dispatching_write_failure_releases_reservation(tmp_path, monkeypatch, capsys):
    """RAM-only ledger fallback prints prominent warning; update_order_record(status='dispatching') error releases reservation."""
    import os
    # 1. Unset MOTUS_PAYMENT_GRANTS_DIR + missing default dir -> RAM-only fallback MUST log WARNING
    monkeypatch.delenv('MOTUS_PAYMENT_GRANTS_DIR', raising=False)
    orig_exists = Path.exists
    orig_access = os.access
    monkeypatch.setattr(Path, 'exists', lambda self: False if str(self).startswith('/opt/phanthy-motus/data') else orig_exists(self))
    monkeypatch.setattr(os, 'access', lambda p, m: False if str(p).startswith('/opt/phanthy-motus/data') else orig_access(p, m))
    v_ram = PaymentGrantVerifier('ram_test_drv', hmac_key='k')
    assert v_ram._ledger_path is None
    captured = capsys.readouterr().out
    assert 'in-memory ONLY' in captured

    # 2. Failure on update_order_record(..., status='dispatching') BEFORE create_order triggers release_unused_reservation
    requester, _, created_orders = _make_fake_armcafe_requester()
    hmac_key = 'armcafe_disp_fail_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12, 'order_poll_interval_s': 0.05}}
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=requester),
        notify=lambda *a: None,
        payment_required=True,
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])
    quote = bundle.dispatch('coffee_maker', {
        'action': 'quote',
        'target_action': 'make_batch',
        'params': {'items': [{'sku_id': '101', 'qty': 1}]},
    })
    priced = [{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}]
    qhash = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=priced, total_fen=1800, canonical_request=quote['canonical_request'],
    )
    grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_disp_fail', jti='jti_disp_fail',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    released = []
    orig_release = verifier.release_unused_reservation

    def spy_release(oid, jti):
        released.append((oid, jti))
        return orig_release(oid, jti)

    def fail_dispatching_update(oid, **kwargs):
        if kwargs.get('status') == 'dispatching':
            raise OSError('disk full before create_order')

    monkeypatch.setattr(verifier, 'release_unused_reservation', spy_release)
    monkeypatch.setattr(verifier, 'update_order_record', fail_dispatching_update)
    with pytest.raises(OSError, match='disk full before create_order'):
        bundle.dispatch('coffee_maker', {
            **quote['canonical_request'],
            '_payment_grant': grant,
            '_priced_items': priced,
            '_total_fen': 1800,
            '_currency': 'CNY',
            '_machine_ref': quote['machine_ref'],
        })
    assert created_orders == []
    assert released == [('ord_disp_fail', 'jti_disp_fail')]
    assert plugin._order_in_progress is False


def test_parse_order_payment_status_fail_closed_and_formats(monkeypatch):
    """parse_order_payment_status matches QarmBot spec §4.2 (NOT_PAY/SUCCESS/CLOSED + totalPrice) and fails closed."""
    from qarmbot.armcafe.coffee_client import parse_order_payment_status

    # Exact QarmBot spec §4.2: NOT_PAY / SUCCESS / CLOSED
    p_open = parse_order_payment_status(
        {'orderUUID': 'u1', 'orderCode': 'DEMO0001', 'tradeState': 'NOT_PAY', 'makeState': 'WAIT_MAKE', 'totalPrice': 12.0},
        expected_order_uuid='u1',
    )
    assert p_open['state'] == 'OPEN'
    assert p_open['paid_fen'] == 1200
    assert p_open['paid_fen_unreported'] is False
    assert p_open['trade_state'] == 'NOT_PAY'
    assert p_open['make_state'] == 'WAIT_MAKE'

    p_paid = parse_order_payment_status(
        {'orderUUID': 'u1', 'orderCode': 'DEMO0001', 'tradeState': 'SUCCESS', 'makeState': 'WAIT_MAKE', 'totalPrice': 12.0},
        expected_order_uuid='u1',
    )
    assert p_paid['state'] == 'PAID'
    assert p_paid['paid_fen'] == 1200
    assert p_paid['provider_txn_id'] == 'DEMO0001'
    assert p_paid['wechat_close_unconfirmed'] is False

    p_closed = parse_order_payment_status(
        {'orderUUID': 'u1', 'tradeState': 'CLOSED', 'totalPrice': 12.0},
        expected_order_uuid='u1',
    )
    assert p_closed['state'] == 'CLOSED'
    assert p_closed['wechat_close_unconfirmed'] is True

    # Mismatched orderUUID fails closed to UNKNOWN
    p_mismatch = parse_order_payment_status(
        {'orderUUID': 'other_uuid', 'tradeState': 'SUCCESS', 'totalPrice': 12.0},
        expected_order_uuid='u1',
    )
    assert p_mismatch['state'] == 'UNKNOWN'

    # Fractional yuan conversion via Decimal avoids float cent-drift (e.g. 9.99, 19.90, 0.01)
    p_frac = parse_order_payment_status(
        {'orderUUID': 'u2', 'tradeState': 'SUCCESS', 'totalPrice': 9.99},
        expected_order_uuid='u2',
    )
    assert p_frac['paid_fen'] == 999
    assert p_frac['paid_fen_unreported'] is False
    p_str = parse_order_payment_status({'tradeState': 'SUCCESS', 'totalPrice': '19.90'})
    assert p_str['paid_fen'] == 1990
    p_cent = parse_order_payment_status({'tradeState': 'SUCCESS', 'totalPrice': '0.01'})
    assert p_cent['paid_fen'] == 1
    p_bad = parse_order_payment_status({'tradeState': 'SUCCESS', 'totalPrice': '-5.0'})
    assert p_bad['paid_fen_unreported'] is True

    # Unrecognized state fails closed to UNKNOWN; env override works
    p_unk = parse_order_payment_status({'tradeState': 'WEIRD_FUTURE_STATE'})
    assert p_unk['state'] == 'UNKNOWN'
    assert p_unk['paid_fen_unreported'] is True

    monkeypatch.setenv('ARMCAFE_PAY_STATUS_PAID_VALUES', 'CUSTOM_CODE_2')
    p4 = parse_order_payment_status({'status': 'CUSTOM_CODE_2', 'totalFee': 1800})
    assert p4['state'] == 'PAID'
    assert p4['paid_fen'] == 1800
    assert p4['paid_fen_unreported'] is False


def test_update_order_record_rolls_back_in_memory_on_save_error(tmp_path, monkeypatch):
    """If _save_ledger_locked raises OSError during update_order_record('dispatching'), in-memory status
    rolls back to 'reserved' so release_unused_reservation succeeds and never burns a paid grant."""
    hmac_key = 'rollback_test_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    qhash = compute_quote_hash(
        currency='CNY', machine_ref='armcafe:eq:12',
        items_priced=[{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}],
        total_fen=1800, canonical_request={'action': 'make_batch', 'items': [{'item_key': 'item_0', 'makeConfigId': 101, 'count': 1}]},
    )
    grant = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_rb_1', jti='jti_rb_1',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    is_dup, rec = verifier.verify_and_reserve(grant, tool_name='coffee_maker', expected_quote_hash=qhash)
    assert is_dup is False
    assert rec['status'] == 'reserved'

    orig_save = verifier._save_ledger_locked
    monkeypatch.setattr(verifier, '_save_ledger_locked', lambda: (_ for _ in ()).throw(OSError('ENOSPC')))
    with pytest.raises(OSError, match='ENOSPC'):
        verifier.update_order_record('ord_rb_1', status='dispatching')

    # In-memory record MUST have rolled back to 'reserved' so release_unused_reservation succeeds!
    assert verifier.get_order_record('ord_rb_1')['status'] == 'reserved'
    # release_unused_reservation also rolls back both orders & jtis on write error
    with pytest.raises(OSError, match='ENOSPC'):
        verifier.release_unused_reservation('ord_rb_1', 'jti_rb_1')
    assert verifier.get_order_record('ord_rb_1')['status'] == 'reserved'
    assert verifier._ledger['jtis'].get('jti_rb_1') == 'ord_rb_1'

    monkeypatch.setattr(verifier, '_save_ledger_locked', orig_save)
    assert verifier.release_unused_reservation('ord_rb_1', 'jti_rb_1') is True
    assert verifier.get_order_record('ord_rb_1') is None


def test_armcafe_hosted_payment_actions_and_anti_double_brew(tmp_path):
    """ArmCafe hosted_* actions return direct PNG QR (image_url), poll /place/status with deviceSn+lang, and NEVER double-brew."""
    create_calls: list[dict] = []
    status_calls: list[dict] = []
    refund_calls: list[dict] = []
    pay_state = {'tradeState': 'NOT_PAY', 'makeState': 'WAIT_MAKE', 'totalPrice': 18.0}

    def hosted_requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith('/user/auth/login'):
            return {'code': 200, 'result': {'token': 'tok', 'mobile': '138', 'corpUUID': 'corp_1', 'expire': 3600}}
        if url.endswith('/order/place/isBusy'):
            return {'code': 200, 'result': {'status': 423 if create_calls else 200, 'message': 'ok'}}
        if url.endswith('/armbot/equipment/material/queryList'):
            return {'code': 200, 'result': {'materialList': [
                {'materialCode': 'cup_hot_10oz', 'countWay': 30, 'cupStatus': 1},
                {'materialCode': 'bean_hoppers1', 'countWay': 30, 'cupStatus': 1},
                {'materialCode': 'milk', 'remain': 500, 'stopThreshold': 5},
            ]}}
        if url.endswith('/armbot/armCafe/makeConfig/queryList'):
            return {'code': 200, 'result': [
                {'id': 101, 'makeConfigId': 101, 'mcUUID': 'mc_101', 'name': 'hot_milk_coffee', 'nameCn': '拿铁', 'price': 18.0, 'state': 1},
            ]}
        if url.endswith('/inCafe/material/queryAll'):
            return {'code': 200, 'result': []}
        if url.endswith('/order/place/create'):
            create_calls.append(dict(payload))
            return {
                'code': 200,
                'result': {
                    'orderUUID': 'vend_order_99',
                    'orderCode': 'IC99',
                    'deviceSn': 'CA1CNP-20261208-0001',
                    'tradeType': 'WECHAT_MCH_ID',
                    'isFree': False,
                    'qrCodeUrl': 'https://coffee.qarmbot.cn/api/order/place/qrcode/vend_order_99/qrcode.png',
                    'duration': 300,
                    'totalPrice': 18.0,
                    'items': [{'otdUUID': 'otd_99_0'}],
                },
            }
        if url.endswith('/order/place/status'):
            status_calls.append(dict(payload))
            return {'code': 200, 'result': {'orderUUID': payload['orderUUID'], 'orderCode': 'IC99', **pay_state}}
        if url.endswith('/order/place/otdstatus'):
            return {'code': 200, 'result': {'makeState': 'SUCCESS'}}
        if url.endswith('/order/tradeDetail/refund'):
            refund_calls.append(dict(payload))
            return {'code': 200, 'result': {'refunded': True}}
        return {'code': 200, 'result': {}}

    hmac_key = 'armcafe_hosted_test_key'
    verifier = PaymentGrantVerifier('armcafe', hmac_key=hmac_key, ledger_path=tmp_path / 'grants.json')
    cfg = {'coffee': {'account': 'u', 'password': 'p', 'equipment_id': 12, 'order_poll_interval_s': 0.05}}
    acp_done = threading.Event()
    acp_payloads: list[dict] = []
    plugin = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=hosted_requester),
        notify=lambda aid, st, p: (acp_payloads.append({'aid': aid, 'st': st, 'p': p}), acp_done.set()),
        payment_required=True,
        grant_verifier=verifier,
    )
    bundle = DriverBundle([plugin])

    # 1. Schema declares hosted_payment capability with supports_close=True
    payable = plugin.get_tools()[0]['inputSchema']['x-payable']
    assert payable['hosted_payment']['supported'] is True
    assert payable['hosted_payment']['auto_fulfills_on_pay'] is True
    assert payable['hosted_payment']['supports_close'] is True

    # 2. Discounted total_fen != sum(subtotals) fails closed PRE_DISPATCH_REJECTED
    quote = bundle.dispatch('coffee_maker', {
        'action': 'quote', 'target_action': 'make_batch', 'params': {'items': [{'sku_id': '101', 'qty': 1}]},
    })
    priced = [{'item_key': 'item_0', 'sku_id': '101', 'qty': 1, 'unit_price_fen': 1800, 'subtotal_fen': 1800}]
    disc_reject = bundle.dispatch('coffee_maker', {
        'action': 'hosted_create_order',
        'order_id': 'ord_disc_reject',
        'canonical_request': quote['canonical_request'],
        'priced_items': priced,
        'total_fen': 1200,
    })
    assert disc_reject['error_code'] == 'PRE_DISPATCH_REJECTED'
    assert len(create_calls) == 0

    # 3. hosted_create_order calls /order/place/create ONCE and returns qr_render_mode='image_url'
    hc = bundle.dispatch('coffee_maker', {
        'action': 'hosted_create_order',
        'order_id': 'ord_hosted_1',
        'canonical_request': quote['canonical_request'],
        'priced_items': priced,
        'total_fen': 1800,
    })
    assert hc['ok'] is True
    assert hc['vendor_order_id'] == 'vend_order_99'
    assert hc['qr_code_url'] == 'https://coffee.qarmbot.cn/api/order/place/qrcode/vend_order_99/qrcode.png'
    assert hc['qr_render_mode'] == 'image_url'
    assert hc['expires_in_s'] >= 330
    assert hc['vendor_item_refs'] == {'item_0': 'otd_99_0'}
    assert hc['vendor_total_fen'] == 1800
    assert len(create_calls) == 1

    # 4. hosted_query_payment sends deviceSn + lang, returns OPEN on NOT_PAY, CLOSED_UNREVOKED on close (even if CLOSED!)
    q_open = bundle.dispatch('coffee_maker', {'action': 'hosted_query_payment', 'order_id': 'ord_hosted_1'})
    assert q_open['state'] == 'OPEN'
    assert status_calls[-1].get('deviceSn') == 'CA1CNP-20261208-0001'
    assert status_calls[-1].get('lang') == 'zh_cn'
    cl_open = bundle.dispatch('coffee_maker', {'action': 'hosted_close_order', 'order_id': 'ord_hosted_1'})
    assert cl_open['outcome'] == 'CLOSED_UNREVOKED'
    pay_state['tradeState'] = 'CLOSED'
    cl_biz_closed = bundle.dispatch('coffee_maker', {'action': 'hosted_close_order', 'order_id': 'ord_hosted_1'})
    assert cl_biz_closed['outcome'] == 'CLOSED_UNREVOKED'

    # 5. After payment (tradeState=SUCCESS), hosted_query_payment returns PAID and hosted_close_order returns ALREADY_PAID
    pay_state['tradeState'] = 'SUCCESS'
    q_paid = bundle.dispatch('coffee_maker', {'action': 'hosted_query_payment', 'order_id': 'ord_hosted_1'})
    assert q_paid['state'] == 'PAID'
    assert q_paid['paid_fen'] == 1800
    cl_paid = bundle.dispatch('coffee_maker', {'action': 'hosted_close_order', 'order_id': 'ord_hosted_1'})
    assert cl_paid['outcome'] == 'ALREADY_PAID'

    # 6. Tampered _vendor_order_ref is rejected PRE_DISPATCH_REJECTED (does not consume grant or double-brew!)
    qhash = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=priced, total_fen=1800, canonical_request=quote['canonical_request'],
    )
    grant_bad = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_hosted_1', jti='jti_bad_ref',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    bad_res = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': grant_bad,
        '_priced_items': priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
        '_vendor_order_ref': {'vendor_order_id': 'spoofed_order'},
    })
    assert bad_res['error_code'] == 'PRE_DISPATCH_REJECTED'
    assert len(create_calls) == 1

    # 7. Legitimate _vendor_order_ref attaches & polls otdstatus WITHOUT calling create_order a second time!
    grant_ok = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_hosted_1', jti='jti_ok_ref',
        tool='coffee_maker', quote_hash=qhash, paid_fen=1800,
    )
    mk_res = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': grant_ok,
        '_priced_items': priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
        '_vendor_order_ref': {'vendor_order_id': 'vend_order_99', 'vendor_item_refs': {'item_0': 'otd_99_0'}},
    })
    assert mk_res['state'] == 'running'
    assert len(create_calls) == 1  # CRITICAL: zero duplicate cloud order!
    plugin.response_sent(mk_res['action_id'])
    assert acp_done.wait(timeout=5.0)
    assert acp_payloads[0]['st'] == 'completed'

    # 8. hosted_refund rejects multi-cup item_key & sub-order partial refund_fen Fail-Closed,
    #    then succeeds for valid 1:1 otdUUID refund
    rf_multi = bundle.dispatch('coffee_maker', {
        'action': 'hosted_refund',
        'order_id': 'ord_hosted_1',
        'vendor_order_id': 'vend_order_99',
        'vendor_item_refs': {'item_0': 'otd_99_0,otd_99_1'},
    })
    assert rf_multi['ok'] is False
    assert '1:1' in rf_multi['error']

    rf_partial = bundle.dispatch('coffee_maker', {
        'action': 'hosted_refund',
        'order_id': 'ord_hosted_1',
        'vendor_order_id': 'vend_order_99',
        'vendor_item_refs': {'item_0': 'otd_99_0'},
        'refund_fen': 500,
        'total_fen': 1800,
    })
    assert rf_partial['ok'] is False
    assert 'Partial-amount' in rf_partial['error']
    assert len(refund_calls) == 0

    rf = bundle.dispatch('coffee_maker', {
        'action': 'hosted_refund',
        'order_id': 'ord_hosted_1',
        'vendor_order_id': 'vend_order_99',
        'vendor_item_refs': {'item_0': 'otd_99_0'},
        'refund_fen': 1800,
        'total_fen': 1800,
    })
    assert rf['ok'] is True
    assert rf['status'] == 'SUCCEEDED'
    assert len(refund_calls) == 1
    assert refund_calls[0]['orderUUID'] == 'vend_order_99'
    assert refund_calls[0]['otdUUID'] == 'otd_99_0'

    # 9. follow_vendor_within_bounds: _total_fen > sum(subtotal_fen) is accepted when quote_hash & paid_fen match;
    #    and idempotent replay of a 'dispatching' grant normalizes state to 'running'.
    qhash_higher = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=priced, total_fen=2100, canonical_request=quote['canonical_request'],
    )
    grant_higher = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_higher_1', jti='jti_higher_1',
        tool='coffee_maker', quote_hash=qhash_higher, paid_fen=2100,
    )
    g_info, _, dup_none = plugin._verify_payment_grant_for_make({
        **quote['canonical_request'],
        '_payment_grant': grant_higher,
        '_priced_items': priced,
        '_total_fen': 2100,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert g_info['order_id'] == 'ord_higher_1'
    assert dup_none is None
    plugin._grant_verifier.update_order_record('ord_higher_1', status='dispatching')
    replay = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': grant_higher,
        '_priced_items': priced,
        '_total_fen': 2100,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
    })
    assert replay['idempotent_replay'] is True
    assert replay['state'] == 'running'

    # 10. Lost or corrupted armcafe_hosted_orders.json MUST return AMBIGUOUS (NEVER PRE_DISPATCH_REJECTED!)
    #     and fulfill_status MUST return 'ambiguous' (NEVER 'not_found') + pass corp_uuid/equipment_id to query_otd_status!
    otd_queries: list[dict] = []
    orig_q_otd = plugin.client.query_otd_status

    def spy_query_otd(uid, *, corp_uuid=None, equipment_id=None):
        otd_queries.append({'uid': uid, 'corp_uuid': corp_uuid, 'equipment_id': equipment_id})
        return orig_q_otd(uid, corp_uuid=corp_uuid, equipment_id=equipment_id)

    plugin.client.query_otd_status = spy_query_otd
    plugin._grant_verifier.update_order_record(
        'ord_hosted_1',
        status='running',
        otd_states={'otd_99_0': 'WAIT_MAKE'},
        corp_uuid='corp_1',
        equipment_id=12,
    )
    with plugin._lock:
        plugin._active_order = None
        plugin._last_order = None
    fs_res = bundle.dispatch('coffee_maker', {'action': 'fulfill_status', 'order_id': 'ord_hosted_1'})
    assert fs_res['ok'] is True
    assert len(otd_queries) == 1
    assert otd_queries[0]['corp_uuid'] == 'corp_1'
    assert otd_queries[0]['equipment_id'] == 12

    # Simulate lost hosted order record -> _vendor_order_ref returns AMBIGUOUS and preserves grant reservation
    with plugin._lock:
        plugin._hosted_orders.clear()
    qhash_lost = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=priced, total_fen=1800, canonical_request=quote['canonical_request'],
    )
    grant_lost = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_hosted_lost', jti='jti_hosted_lost',
        tool='coffee_maker', quote_hash=qhash_lost, paid_fen=1800,
    )
    lost_res = bundle.dispatch('coffee_maker', {
        **quote['canonical_request'],
        '_payment_grant': grant_lost,
        '_priced_items': priced,
        '_total_fen': 1800,
        '_currency': 'CNY',
        '_machine_ref': quote['machine_ref'],
        '_vendor_order_ref': {'vendor_order_id': 'vend_lost_77'},
    })
    assert lost_res['error_code'] == 'AMBIGUOUS'
    assert plugin._grant_verifier.get_order_record('ord_hosted_lost')['status'] == 'ambiguous'
    fs_lost = bundle.dispatch('coffee_maker', {'action': 'fulfill_status', 'order_id': 'ord_hosted_lost'})
    assert fs_lost['status'] == 'ambiguous'

    # Corrupt hosted_orders file -> _load_hosted_orders sets _hosted_orders_corrupt and fulfill_status returns ambiguous
    plugin._hosted_orders_path.write_text('{corrupt json', encoding='utf-8')
    plugin._load_hosted_orders()
    assert plugin._hosted_orders_corrupt is True
    fs_corrupt = bundle.dispatch('coffee_maker', {'action': 'fulfill_status', 'order_id': 'ord_unknown_after_corrupt'})
    assert fs_corrupt['status'] == 'ambiguous'

    # Even when grant ledger ALREADY has disk_rec with status='reserved' (no otd_uuids) because
    # _start_make crashed right after verify_and_reserve(), fulfill_status MUST NOT return 'not_found'
    # while _hosted_orders_corrupt is True OR while hosted_rec exists!
    qhash_res_only = compute_quote_hash(
        currency='CNY', machine_ref=quote['machine_ref'],
        items_priced=priced, total_fen=1800, canonical_request=quote['canonical_request'],
    )
    grant_res_only = _sign_hmac_grant(
        hmac_key=hmac_key, order_id='ord_reserved_crash', jti='jti_reserved_crash',
        tool='coffee_maker', quote_hash=qhash_res_only, paid_fen=1800,
    )
    plugin._grant_verifier.verify_and_reserve(
        grant_res_only, tool_name='coffee_maker', expected_quote_hash=qhash_res_only,
    )
    fs_res_corrupt = bundle.dispatch('coffee_maker', {'action': 'fulfill_status', 'order_id': 'ord_reserved_crash'})
    assert fs_res_corrupt['status'] == 'ambiguous'

    # Now restore clean hosted_rec (without otd_uuids) -> still 'ambiguous', NEVER 'not_found'
    plugin._hosted_orders_corrupt = False
    with plugin._lock:
        plugin._hosted_orders['ord_reserved_crash'] = {
            'order_id': 'ord_reserved_crash', 'vendor_order_id': 'vend_rc_1', 'otd_uuids': [],
        }
    fs_res_hosted = bundle.dispatch('coffee_maker', {'action': 'fulfill_status', 'order_id': 'ord_reserved_crash'})
    assert fs_res_hosted['status'] == 'ambiguous'

    # hosted_create_order fails closed if priced_items is missing/empty while total_fen > 0
    bad_empty_items = bundle.dispatch('coffee_maker', {
        'action': 'hosted_create_order',
        'order_id': 'ord_empty_priced',
        'canonical_request': quote['canonical_request'],
        'priced_items': [],
        'total_fen': 1800,
    })
    assert bad_empty_items['error_code'] == 'PRE_DISPATCH_REJECTED'
    plugin.stop()

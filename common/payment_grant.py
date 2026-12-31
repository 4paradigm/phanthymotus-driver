"""ROS-free single-use payment grant verifier and anti-replay ledger for x-payable drivers.

The canonical quote-hash and signing payload definitions here MUST stay byte-for-byte
identical to `phanthymotus/agent-core/src/commerce/grant.py`.

Deployment note: Ed25519 verification (production default) requires `cryptography>=43.0`
installed in the driver container image (e.g. via the driver's `requirements.txt`).
"""

from __future__ import annotations

import base64
import copy
import hashlib
import hmac
import json
import os
import tempfile
import threading
import time
from pathlib import Path
from typing import Any

try:
    from cryptography.exceptions import InvalidSignature
    from cryptography.hazmat.primitives.asymmetric import ed25519
    _HAS_CRYPTO = True
except ImportError:
    _HAS_CRYPTO = False

    class _MissingInvalidSignature(Exception):
        """Sentinel placeholder when cryptography is absent; never matches unrelated exceptions."""

    InvalidSignature = _MissingInvalidSignature  # type: ignore[misc,assignment]


class PaymentGrantError(ValueError):
    """Raised when a driver rejects a paid execution due to missing/invalid/replayed grant."""

    def __init__(self, message: str, *, code: str = 'invalid_grant'):
        super().__init__(message)
        self.code = code


def canonical_json(obj: Any) -> bytes:
    return json.dumps(obj, sort_keys=True, separators=(',', ':'), ensure_ascii=False).encode('utf-8')


def compute_quote_hash(
    *,
    currency: str,
    machine_ref: str,
    items_priced: list[dict[str, Any]],
    total_fen: int,
    canonical_request: dict[str, Any],
) -> str:
    """Compute canonical SHA-256 digest matching Agent Core's `commerce.grant.compute_quote_hash`."""
    normalized_items = [
        {
            'item_key': str(it['item_key']),
            'sku_id': str(it['sku_id']),
            'qty': int(it['qty']),
            'unit_price_fen': int(it['unit_price_fen']),
            'subtotal_fen': int(it.get('subtotal_fen', int(it['unit_price_fen']) * int(it['qty']))),
        }
        for it in items_priced
    ]
    payload = {
        'v': 1,
        'currency': str(currency),
        'machine_ref': str(machine_ref),
        'items_priced': normalized_items,
        'total_fen': int(total_fen),
        'canonical_request': canonical_request,
    }
    return 'sha256:' + hashlib.sha256(canonical_json(payload)).hexdigest()


def grant_signing_bytes(grant_body: dict[str, Any]) -> bytes:
    body = {k: v for k, v in grant_body.items() if k != 'sig'}
    return canonical_json(body)


class PaymentGrantVerifier:
    """Verifies Core-issued `_payment_grant` tokens and persists a crash-safe anti-replay ledger."""

    # 7-day anti-replay retention covers WeChat/Alipay T+1 settlement & dispute windows;
    # 30s clock-skew tolerance accommodates normal NTP drift between Core and driver containers.
    RETENTION_SECONDS = 7 * 86400
    CLOCK_SKEW_SECONDS = 30

    def __init__(
        self,
        driver_name: str,
        *,
        public_key_b64: str | None = None,
        hmac_key: str | None = None,
        ledger_path: Path | str | None = None,
    ):
        self._driver_name = str(driver_name or 'driver').strip()
        self._lock = threading.RLock()
        self._public_key_b64 = (public_key_b64 or '').strip()
        self._hmac_key = (hmac_key or '').strip()
        self._ledger_path = self._resolve_ledger_path(ledger_path)
        self._ledger: dict[str, Any] = {'orders': {}, 'jtis': {}}
        self._ledger_corrupt_reason: str | None = None
        self._logged_key_warn: set[str] = set()
        self._load_keys_from_env_if_unset()
        self._load_ledger()

    def _resolve_ledger_path(self, explicit: Path | str | None) -> Path | None:
        if explicit is not None:
            return Path(explicit)
        grants_dir = os.environ.get('MOTUS_PAYMENT_GRANTS_DIR', '').strip()
        if grants_dir:
            return Path(grants_dir) / f'{self._driver_name}.json'
        default_dir = Path('/opt/phanthy-motus/data/grants')
        if default_dir.exists() or os.access('/opt/phanthy-motus/data', os.W_OK):
            print(
                f'[payment_grant] WARNING ({self._driver_name}): MOTUS_PAYMENT_GRANTS_DIR is not set; '
                f'falling back to {default_dir / (self._driver_name + ".json")} — mount a persistent '
                'volume and set MOTUS_PAYMENT_GRANTS_DIR in service.yml so anti-replay survives container recreation.',
                flush=True,
            )
            return default_dir / f'{self._driver_name}.json'
        print(
            f'[payment_grant] WARNING ({self._driver_name}): MOTUS_PAYMENT_GRANTS_DIR is not set and '
            f'{default_dir} is unavailable; running anti-replay ledger in-memory ONLY (replay protection '
            'will not survive container restart). Set MOTUS_PAYMENT_GRANTS_DIR with a persistent bind mount.',
            flush=True,
        )
        return None

    def _load_keys_from_env_if_unset(self) -> None:
        if not self._public_key_b64:
            env_pub = os.environ.get('MOTUS_PAYMENT_GRANT_PUBLIC_KEY', '').strip()
            if env_pub:
                self._public_key_b64 = env_pub
            else:
                pub_file = os.environ.get('MOTUS_PAYMENT_GRANT_PUBLIC_KEY_FILE', '').strip()
                if not pub_file:
                    for cand in (
                        '/opt/phanthy-motus/data/commerce/public/grant_public.key',
                        '/opt/phanthy-motus/data/commerce/grant_public.key',
                    ):
                        if Path(cand).is_file():
                            pub_file = cand
                            break
                if pub_file:
                    pub_path = Path(pub_file)
                    if pub_path.is_file():
                        self._public_key_b64 = pub_path.read_text(encoding='utf-8').strip()
                    elif pub_path.is_dir():
                        warn_key = f'dir:{pub_file}'
                        if warn_key not in self._logged_key_warn:
                            self._logged_key_warn.add(warn_key)
                            print(
                                f'[payment_grant] CRITICAL ({self._driver_name}): '
                                f'MOTUS_PAYMENT_GRANT_PUBLIC_KEY_FILE={pub_file} is a directory '
                                '(Docker bind-mount trap: ensure Agent Core created grant_public.key '
                                'before recreating this driver container).',
                                flush=True,
                            )
                    elif not pub_path.exists():
                        warn_key = f'missing:{pub_file}'
                        if warn_key not in self._logged_key_warn:
                            self._logged_key_warn.add(warn_key)
                            print(
                                f'[payment_grant] WARNING ({self._driver_name}): public key file '
                                f'not found yet at {pub_file}; will reload lazily once Agent Core writes it.',
                                flush=True,
                            )

        if not self._hmac_key:
            # Dev-only symmetric fallback: ONLY load when MOTUS_PAYMENT_GRANT_ALG=hmac-sha256
            # is explicitly opted in AND key is supplied via env (matching Agent Core's grant.py).
            requested_alg = os.environ.get('MOTUS_PAYMENT_GRANT_ALG', '').strip().lower()
            if requested_alg == 'hmac-sha256':
                env_hmac = os.environ.get('MOTUS_PAYMENT_GRANT_HMAC_KEY', '').strip()
                if env_hmac:
                    self._hmac_key = env_hmac
                    if 'hmac_env' not in self._logged_key_warn:
                        self._logged_key_warn.add('hmac_env')
                        print(
                            f'[payment_grant] WARNING ({self._driver_name}): loaded dev-only symmetric '
                            'HMAC key from MOTUS_PAYMENT_GRANT_HMAC_KEY; use Ed25519 public key in production.',
                            flush=True,
                        )
                else:
                    hmac_file = os.environ.get('MOTUS_PAYMENT_GRANT_HMAC_KEY_FILE', '').strip()
                    if hmac_file and Path(hmac_file).is_file():
                        self._hmac_key = Path(hmac_file).read_text(encoding='utf-8').strip()
                        warn_key = f'hmac_file:{hmac_file}'
                        if warn_key not in self._logged_key_warn:
                            self._logged_key_warn.add(warn_key)
                            print(
                                f'[payment_grant] WARNING ({self._driver_name}): loaded dev-only symmetric '
                                f'HMAC key from MOTUS_PAYMENT_GRANT_HMAC_KEY_FILE={hmac_file}; '
                                'use Ed25519 public key in production.',
                                flush=True,
                            )

    @property
    def configured(self) -> bool:
        with self._lock:
            if not ((self._public_key_b64 and _HAS_CRYPTO) or self._hmac_key):
                self._load_keys_from_env_if_unset()
            return bool((self._public_key_b64 and _HAS_CRYPTO) or self._hmac_key)

    def _load_ledger(self) -> None:
        if self._ledger_path is None or not self._ledger_path.exists():
            return
        try:
            data = json.loads(self._ledger_path.read_text(encoding='utf-8'))
            if not isinstance(data, dict) or not isinstance(data.get('orders', {}), dict) or not isinstance(data.get('jtis', {}), dict):
                raise ValueError('grant ledger root must be a JSON object with orders/jtis dicts')
            self._ledger = {
                'orders': dict(data.get('orders') or {}),
                'jtis': dict(data.get('jtis') or {}),
            }
        except (OSError, ValueError) as exc:
            # Fail-Closed: NEVER reset to an empty ledger or overwrite a corrupt file, otherwise
            # previously consumed grants could be replayed within their TTL. Refuse paid dispatch
            # until an operator inspects/repairs the ledger file.
            self._ledger_corrupt_reason = f'unreadable grant ledger at {self._ledger_path}: {type(exc).__name__}: {exc}'
            print(f'[payment_grant] CRITICAL: {self._ledger_corrupt_reason} — refusing paid grants (fail-closed)', flush=True)

    def _save_ledger_locked(self) -> None:
        if self._ledger_corrupt_reason is not None:
            raise PaymentGrantError(
                f'Anti-replay ledger corrupted ({self._ledger_corrupt_reason}); refusing to overwrite',
                code='ledger_corrupt',
            )
        if self._ledger_path is None:
            return
        cutoff = time.time() - self.RETENTION_SECONDS
        orders = dict(self._ledger.get('orders') or {})
        jtis = dict(self._ledger.get('jtis') or {})
        stale_orders = [oid for oid, rec in orders.items() if float(rec.get('updated_at', 0)) < cutoff]
        for oid in stale_orders:
            rec = orders.pop(oid, None)
            if rec and rec.get('jti'):
                jtis.pop(rec['jti'], None)
        payload_to_write = {'orders': orders, 'jtis': jtis}

        self._ledger_path.parent.mkdir(parents=True, exist_ok=True)
        tmp_path: Path | None = None
        try:
            with tempfile.NamedTemporaryFile(
                mode='w', encoding='utf-8', dir=str(self._ledger_path.parent),
                prefix='.grant-', delete=False,
            ) as fh:
                tmp_path = Path(fh.name)
                json.dump(payload_to_write, fh, ensure_ascii=False)
                fh.flush()
                os.fsync(fh.fileno())
            tmp_path.replace(self._ledger_path)
            tmp_path = None
            # Commit pruned snapshot to in-memory ledger ONLY after durable rename succeeds.
            self._ledger = payload_to_write
            # Best-effort directory fsync so the rename itself survives sudden power loss on POSIX.
            try:
                dir_fd = os.open(str(self._ledger_path.parent), os.O_RDONLY)
                try:
                    os.fsync(dir_fd)
                finally:
                    os.close(dir_fd)
            except OSError:
                pass
        finally:
            if tmp_path is not None:
                tmp_path.unlink(missing_ok=True)

    def _verify_signature(self, grant: dict[str, Any]) -> None:
        alg = str(grant.get('alg') or '').strip().lower()
        sig = str(grant.get('sig') or '').strip()
        payload = grant_signing_bytes(grant)

        if alg == 'ed25519':
            if not self._public_key_b64:
                with self._lock:
                    self._load_keys_from_env_if_unset()
            if not self._public_key_b64:
                raise PaymentGrantError(
                    'Driver has no Ed25519 payment grant public key configured',
                    code='verifier_not_configured',
                )
            if not _HAS_CRYPTO:
                raise PaymentGrantError(
                    'Driver environment lacks cryptography package for Ed25519 grant verification',
                    code='verifier_not_configured',
                )
            if not sig.startswith('ed25519:'):
                raise PaymentGrantError('Malformed Ed25519 signature prefix', code='bad_signature')
            try:
                raw_pub = base64.b64decode(self._public_key_b64)
                raw_sig = base64.b64decode(sig[len('ed25519:'):])
                pub = ed25519.Ed25519PublicKey.from_public_bytes(raw_pub)
                pub.verify(raw_sig, payload)
            except (InvalidSignature, ValueError, TypeError) as exc:
                raise PaymentGrantError('Invalid Ed25519 payment grant signature', code='bad_signature') from exc
            return

        if alg == 'hmac-sha256':
            if not self._hmac_key:
                with self._lock:
                    self._load_keys_from_env_if_unset()
            if not self._hmac_key:
                raise PaymentGrantError(
                    'Driver has no HMAC payment grant key configured',
                    code='verifier_not_configured',
                )
            if not sig.startswith('hmac-sha256:'):
                raise PaymentGrantError('Malformed HMAC signature prefix', code='bad_signature')
            expected = hmac.new(self._hmac_key.encode('utf-8'), payload, hashlib.sha256).hexdigest()
            supplied = sig[len('hmac-sha256:'):]
            if not hmac.compare_digest(supplied.lower(), expected.lower()):
                raise PaymentGrantError('Invalid HMAC-SHA256 payment grant signature', code='bad_signature')
            return

        raise PaymentGrantError(f'Unsupported payment grant algorithm: {alg!r}', code='alg_mismatch')

    def verify_and_reserve(
        self,
        grant: Any,
        *,
        tool_name: str,
        expected_quote_hash: str,
        now: float | None = None,
    ) -> tuple[bool, dict[str, Any]]:
        """Verify signature, expiry, tool, quote_hash, and anti-replay ledger.

        Returns `(is_duplicate, record)`.
        - `is_duplicate=True`: same `(order_id, jti)` retry (idempotent; caller should NOT re-execute hardware).
        - `is_duplicate=False`: fresh grant atomically reserved in ledger.
        """
        if self._ledger_corrupt_reason is not None:
            raise PaymentGrantError(
                f'Anti-replay grant ledger corrupted; paid dispatch halted until repaired ({self._ledger_corrupt_reason})',
                code='ledger_corrupt',
            )
        if not isinstance(grant, dict):
            raise PaymentGrantError('Missing or malformed _payment_grant object', code='missing_grant')
        if grant.get('v') != 1:
            raise PaymentGrantError(f'Unsupported grant version: {grant.get("v")!r}', code='invalid_format')

        for req_key in ('order_id', 'jti', 'tool', 'quote_hash', 'paid_fen', 'currency', 'fulfill_nonce', 'iat', 'exp', 'sig', 'alg'):
            if grant.get(req_key) in (None, ''):
                raise PaymentGrantError(f'Payment grant missing field: {req_key}', code='invalid_format')

        self._verify_signature(grant)

        now_ts = time.time() if now is None else float(now)
        iat = float(grant['iat'])
        exp = float(grant['exp'])
        if now_ts > exp + self.CLOCK_SKEW_SECONDS:
            raise PaymentGrantError('Payment grant has expired', code='expired')
        if iat > now_ts + self.CLOCK_SKEW_SECONDS:
            raise PaymentGrantError('Payment grant iat is in the future', code='expired')

        if str(grant['tool']) != str(tool_name):
            raise PaymentGrantError(
                f'Payment grant tool mismatch: expected {tool_name!r}, got {grant["tool"]!r}',
                code='tool_mismatch',
            )

        if not hmac.compare_digest(str(grant['quote_hash']), str(expected_quote_hash)):
            raise PaymentGrantError(
                'Payment grant quote_hash does not match execution parameters/prices',
                code='quote_hash_mismatch',
            )

        order_id = str(grant['order_id'])
        jti = str(grant['jti'])

        with self._lock:
            existing_order = self._ledger['orders'].get(order_id)
            jti_owner = self._ledger['jtis'].get(jti)

            if existing_order is not None:
                if existing_order.get('jti') == jti:
                    return True, dict(existing_order)
                raise PaymentGrantError(
                    f'Order {order_id} was already fulfilled/reserved with a different grant jti',
                    code='grant_replayed',
                )

            if jti_owner is not None and jti_owner != order_id:
                raise PaymentGrantError(f'Payment grant jti {jti} was already consumed', code='grant_replayed')

            record = {
                'order_id': order_id,
                'jti': jti,
                'fulfill_nonce': str(grant['fulfill_nonce']),
                'paid_fen': int(grant['paid_fen']),
                'currency': str(grant['currency']),
                'quote_hash': str(grant['quote_hash']),
                'status': 'reserved',
                'action_id': '',
                'order_code': None,
                'order_uuid': None,
                'otd_uuids': [],
                'otd_states': {},
                'item_keys': [],
                'item_outcomes': [],
                'created_at': now_ts,
                'updated_at': now_ts,
            }
            self._ledger['orders'][order_id] = record
            self._ledger['jtis'][jti] = order_id
            try:
                self._save_ledger_locked()
            except PaymentGrantError:
                self._ledger['orders'].pop(order_id, None)
                self._ledger['jtis'].pop(jti, None)
                raise
            except OSError as exc:
                self._ledger['orders'].pop(order_id, None)
                self._ledger['jtis'].pop(jti, None)
                raise PaymentGrantError(
                    f'Failed to persist anti-replay ledger: {type(exc).__name__}: {exc}',
                    code='ledger_write_failed',
                ) from exc
            return False, dict(record)

    def update_order_record(self, order_id: str, **updates: Any) -> dict[str, Any] | None:
        with self._lock:
            rec = self._ledger['orders'].get(order_id)
            if rec is None:
                return None
            prev = copy.deepcopy(rec)
            rec.update(updates)
            rec['updated_at'] = time.time()
            try:
                self._save_ledger_locked()
            except BaseException:
                # Roll back in-memory mutation if disk persistence fails so callers still
                # in pre-dispatch phase can cleanly release an unused 'reserved' grant.
                self._ledger['orders'][order_id] = prev
                raise
            return dict(rec)

    def release_unused_reservation(self, order_id: str, jti: str) -> bool:
        """Release a 'reserved' grant entry when pre-dispatch failed strictly BEFORE invoking hardware.

        Never releases entries that progressed to 'running' or terminal states, preserving strict
        anti-replay protection once any physical work has started.
        """
        with self._lock:
            rec = self._ledger['orders'].get(order_id)
            if rec is None or rec.get('status') != 'reserved' or rec.get('jti') != jti:
                return False
            prev_rec = copy.deepcopy(rec)
            prev_jti_owner = self._ledger['jtis'].get(jti)
            self._ledger['orders'].pop(order_id, None)
            if prev_jti_owner == order_id:
                self._ledger['jtis'].pop(jti, None)
            try:
                self._save_ledger_locked()
            except BaseException:
                # Roll back in-memory ledger if disk persistence fails so memory stays
                # strictly consistent with the durable grant file on disk.
                self._ledger['orders'][order_id] = prev_rec
                if prev_jti_owner is not None:
                    self._ledger['jtis'][jti] = prev_jti_owner
                raise
            return True

    def get_order_record(self, order_id: str) -> dict[str, Any] | None:
        with self._lock:
            rec = self._ledger['orders'].get(order_id)
            return dict(rec) if rec is not None else None

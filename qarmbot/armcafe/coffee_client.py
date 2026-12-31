"""HTTPS REST client for the ArmBot / ArmCafe cloud coffee machine API."""

from __future__ import annotations

import base64
import hashlib
import json
import os
import tempfile
import threading
import time
import uuid
from decimal import Decimal, InvalidOperation, ROUND_HALF_UP
from pathlib import Path
from typing import Any, Callable
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

DEFAULT_BASE_URL = "https://coffee.qarmbot.cn/api"
PORTAL_APP_CODE = "inCafe"
MAX_PRINT_IMAGE_BYTES = 2 * 1024 * 1024
DEFAULT_UPLOAD_SUBDIR = "armcafe_uploads"

def yuan_to_fen(value: Any) -> int | None:
    """Convert a yuan amount (str/int/float/Decimal) to exact integer fen using Decimal."""
    if value is None or isinstance(value, bool):
        return None
    raw = str(value).strip()
    if not raw:
        return None
    try:
        dec = Decimal(raw)
    except InvalidOperation:
        return None
    if not dec.is_finite() or dec < 0:
        return None
    return int((dec * Decimal("100")).quantize(Decimal("1"), rounding=ROUND_HALF_UP))


def _to_nonneg_int(value: Any) -> int | None:
    if value is None or isinstance(value, bool):
        return None
    raw = str(value).strip()
    if not raw:
        return None
    try:
        dec = Decimal(raw)
    except InvalidOperation:
        return None
    if not dec.is_finite() or dec < 0:
        return None
    return int(dec.quantize(Decimal("1"), rounding=ROUND_HALF_UP))


def parse_equipment_id(value: Any) -> int | None:
    if value is None or isinstance(value, str) and not value.strip():
        return None
    if isinstance(value, bool) or not isinstance(value, (int, str)):
        raise ValueError("equipment_id must be a positive integer")
    try:
        equipment_id = int(value)
    except ValueError:
        raise ValueError("equipment_id must be a positive integer") from None
    if equipment_id <= 0:
        raise ValueError("equipment_id must be a positive integer")
    return equipment_id


BUSY_STATUS_DESCRIPTIONS: dict[int, str] = {
    200: "idle",
    400: "bad_request",
    403: "forbidden",
    406: "out_of_materials",
    409: "config_error",
    410: "offline",
    415: "not_operating",
    423: "busy",
    500: "server_error",
}

DEVICE_STATUS_DESCRIPTIONS: dict[int, str] = {
    1: "normal",
    2: "upgrading",
    3: "abnormal",
    4: "cleaning",
    5: "disinfecting",
    6: "making",
    7: "waiting_pickup",
    8: "abnormal",
}

SIMPLE_DEVICE_OPERATIONS: frozenset[str] = frozenset(
    {
        "turnOn",
        "turnOff",
        "poweron",
        "poweroff",
        "armreset",
        "recovery",
        "clean",
        "disinfection",
        "jugclean",
        "jugback",
        "sinkclean",
        "syrupclean",
    }
)

ORDER_OPERATIONS: frozenset[str] = frozenset(
    {
        "pause",
        "cancelPause",
        "ignore",
        "cancelIgnore",
        "redo",
    }
)

# QarmBot/inCafe `/api/order/place/status` `tradeState` values (spec §4.2):
#   - `NOT_PAY` -> OPEN (unpaid)
#   - `SUCCESS` -> PAID (settled; still track fulfillment via otdstatus / makeState)
#   - `CLOSED`  -> CLOSED (business order closed; does NOT confirm WeChat-side revocation)
# Additional aliases stay supported for backwards/future compatibility; unknown values fail closed.
_HOSTED_PAID_VALUES = frozenset({
    "SUCCESS", "PAID", "PAY_SUCCESS", "TRADE_SUCCESS", "COMPLETED", "FINISHED", "ALREADY_PAID",
})
_HOSTED_OPEN_VALUES = frozenset({
    "NOT_PAY", "NOTPAY", "UNPAID", "WAIT_PAY", "WAITING_PAY", "PENDING", "PAYING", "CREATED", "OPEN", "INIT",
})
_HOSTED_CLOSED_VALUES = frozenset({
    "CLOSED", "CANCELLED", "CANCELED", "REVOKED", "PAY_CANCELLED",
})
_HOSTED_EXPIRED_VALUES = frozenset({
    "EXPIRED", "TIMEOUT", "OVERDUE",
})
_HOSTED_REFUNDED_VALUES = frozenset({
    "REFUNDED", "REFUND_SUCCESS", "FULL_REFUNDED",
})


def parse_order_payment_status(
    result: Any,
    *,
    expected_order_uuid: str | None = None,
) -> dict[str, Any]:
    """Normalize QarmBot/inCafe `POST /api/order/place/status` result into `motus.payable/1` status shape.

    Aligned with QarmBot/inCafe API spec §4.2 (`tradeState`: `NOT_PAY` | `SUCCESS` | `CLOSED`,
    `totalPrice`, `orderUUID`, `orderCode`, `makeState`, `deviceSn`).
    Fail-Closed: unrecognized status values or mismatched `orderUUID` normalize to `"UNKNOWN"`.
    """
    if not isinstance(result, dict):
        return {
            "state": "UNKNOWN",
            "paid_fen": 0,
            "paid_fen_unreported": True,
            "provider_txn_id": "",
            "trade_state": "",
            "make_state": "",
            "order_code": "",
            "wechat_close_unconfirmed": False,
        }

    resp_uuid = str(result.get("orderUUID") or "").strip()
    if expected_order_uuid and resp_uuid and resp_uuid != str(expected_order_uuid).strip():
        return {
            "state": "UNKNOWN",
            "paid_fen": 0,
            "paid_fen_unreported": True,
            "provider_txn_id": "",
            "trade_state": "ORDER_UUID_MISMATCH",
            "make_state": "",
            "order_code": "",
            "wechat_close_unconfirmed": False,
        }

    extra_paid = {
        tok.strip().upper()
        for tok in os.environ.get("ARMCAFE_PAY_STATUS_PAID_VALUES", "").split(",")
        if tok.strip()
    }
    paid_values = _HOSTED_PAID_VALUES | extra_paid

    state = "UNKNOWN"
    raw_trade_state = ""
    if result.get("isPaid") is True or result.get("paid") is True:
        state = "PAID"
        raw_trade_state = "PAID"
    else:
        raw_status = None
        # Spec §4.2 authoritative key `tradeState` checked first.
        for key in ("tradeState", "payStatus", "payState", "paymentStatus", "orderStatus", "status", "state"):
            if result.get(key) not in (None, ""):
                raw_status = result[key]
                break
        if raw_status is not None:
            norm = str(raw_status).strip().upper()
            raw_trade_state = norm
            if norm in paid_values:
                state = "PAID"
            elif norm in _HOSTED_OPEN_VALUES:
                state = "OPEN"
            elif norm in _HOSTED_CLOSED_VALUES:
                state = "CLOSED"
            elif norm in _HOSTED_EXPIRED_VALUES:
                state = "EXPIRED"
            elif norm in _HOSTED_REFUNDED_VALUES:
                state = "REFUNDED"

    paid_fen = 0
    paid_fen_unreported = True
    for fen_key in ("paidFen", "paid_fen", "totalFee", "payFee"):
        parsed_fen = _to_nonneg_int(result.get(fen_key))
        if parsed_fen is not None:
            paid_fen = parsed_fen
            paid_fen_unreported = False
            break
    if paid_fen_unreported:
        for yuan_key in ("paidAmount", "payAmount", "realAmount", "actualAmount", "paidPrice", "totalPrice"):
            parsed_fen = yuan_to_fen(result.get(yuan_key))
            if parsed_fen is not None:
                paid_fen = parsed_fen
                paid_fen_unreported = False
                break

    txn_id = ""
    for txn_key in ("transactionId", "wxTransactionId", "tradeNo", "payOrderNo", "orderCode", "orderUUID"):
        if result.get(txn_key):
            txn_id = str(result[txn_key]).strip()
            break

    return {
        "state": state,
        "paid_fen": max(0, paid_fen),
        "paid_fen_unreported": paid_fen_unreported,
        "provider_txn_id": txn_id,
        "trade_state": raw_trade_state,
        "make_state": str(result.get("makeState") or "").strip(),
        "order_code": str(result.get("orderCode") or "").strip(),
        # Per QarmBot spec §4.2: tradeState=CLOSED only means the business order closed and
        # does NOT confirm WeChat-side QR revocation (WeChat QR expires naturally at 330s).
        "wechat_close_unconfirmed": state == "CLOSED",
    }


class CoffeeApiError(RuntimeError):
    """Raised when the ArmCafe cloud API returns an error or transport failure."""

    def __init__(self, message: str, *, code: int | None = None, payload: Any = None):
        super().__init__(message)
        self.code = code
        self.payload = payload


def compute_md5_sign(params: dict[str, Any], secret: str) -> str:
    """Compute ArmCafe MD5 signature: md5(f'{secret}&{k=v&...}&{secret}').

    MD5 is mandated by the vendor's cloud API specification (not a local choice).
    Null values and existing 'sign' keys are excluded; keys are sorted ascending.
    """
    items: list[str] = []
    for key in sorted(params.keys()):
        if key == "sign":
            continue
        value = params[key]
        if value is None:
            continue
        if isinstance(value, bool):
            rendered = "true" if value else "false"
        elif isinstance(value, (dict, list)):
            rendered = json.dumps(value, ensure_ascii=False, separators=(",", ":"))
        else:
            rendered = str(value)
        items.append(f"{key}={rendered}")
    string_a = "&".join(items)
    raw = f"{secret}&{string_a}&{secret}"
    return hashlib.md5(raw.encode("utf-8")).hexdigest()


def _detect_image_type(data: bytes, filename: str | None = None) -> tuple[str, str]:
    """Validate PNG/JPEG magic bytes and return (content_type, safe_filename)."""
    if data.startswith(b"\x89PNG\r\n\x1a\n"):
        ext = ".png"
        ctype = "image/png"
    elif data.startswith(b"\xff\xd8\xff"):
        ext = ".jpg"
        ctype = "image/jpeg"
    else:
        raise ValueError("print image must be a valid JPEG (.jpg/.jpeg) or PNG (.png) image")

    safe_name = Path(filename).name if filename else f"print_image{ext}"
    lower = safe_name.lower()
    if ctype == "image/png" and not lower.endswith(".png"):
        safe_name = f"{Path(safe_name).stem or 'print_image'}.png"
    elif ctype == "image/jpeg" and not lower.endswith((".jpg", ".jpeg")):
        safe_name = f"{Path(safe_name).stem or 'print_image'}.jpg"
    return ctype, safe_name


def _extract_uploaded_url(data: dict[str, Any]) -> str:
    for key in ("result", "data"):
        val = data.get(key)
        if isinstance(val, str) and val.strip():
            return val.strip()
        if isinstance(val, dict):
            for subkey in ("url", "fileUrl", "imageUrl", "path"):
                subval = val.get(subkey)
                if isinstance(subval, str) and subval.strip():
                    return subval.strip()
    return ""


def _resolve_upload_path(file_path: str, allowed_dirs: tuple[Path, ...]) -> Path:
    """Resolve *file_path* and verify it stays within one of *allowed_dirs*."""
    raw = Path(str(file_path))
    resolved = raw.resolve(strict=False)
    for root in allowed_dirs:
        root_resolved = root.resolve(strict=False)
        try:
            resolved.relative_to(root_resolved)
            return resolved
        except ValueError:
            continue
    roots_str = ", ".join(str(r.resolve(strict=False)) for r in allowed_dirs)
    raise ValueError(
        f"print_image_path must reside under an allowed upload directory ({roots_str})"
    )


class CoffeeApiClient:
    """Thread-safe ArmCafe REST client with token caching, MD5 signing, and portal O&M APIs."""

    def __init__(
        self,
        config: dict[str, Any] | None = None,
        *,
        requester: Callable[[str, dict[str, Any], dict[str, str], float], dict[str, Any]] | None = None,
        multipart_requester: Callable[[str, bytes, dict[str, str], float], dict[str, Any]] | None = None,
        clock: Callable[[], float] = time.time,
    ):
        cfg = (config or {}).get("coffee", config or {})
        self._lock = threading.RLock()
        self._auth_lock = threading.Lock()
        self._cred_epoch = 0
        self._requester = requester
        self._multipart_requester = multipart_requester
        self._clock = clock

        raw_base_url = (
            os.environ.get("ARMCAFE_API_BASE_URL")
            or DEFAULT_BASE_URL
        ).strip().rstrip("/")
        if not raw_base_url.lower().startswith("https://"):
            raise ValueError("ARMCAFE_API_BASE_URL must use https://")
        self.base_url = raw_base_url
        self.account = (os.environ.get("ARMCAFE_ACCOUNT") or str(cfg.get("account", ""))).strip()
        self.password = (os.environ.get("ARMCAFE_PASSWORD") or str(cfg.get("password", ""))).strip()
        self.corp_uuid = (os.environ.get("ARMCAFE_CORP_UUID") or str(cfg.get("corp_uuid", ""))).strip()
        self.wxmini_admin_token = (
            os.environ.get("ARMCAFE_WXMINI_ADMIN_TOKEN")
            or str(cfg.get("wxmini_admin_token", ""))
        ).strip()
        env_eq = os.environ.get("ARMCAFE_EQUIPMENT_ID", "").strip()
        raw_eq = env_eq if env_eq else cfg.get("equipment_id", 0)
        try:
            self.equipment_id = int(raw_eq) if raw_eq not in (None, "") else 0
        except (TypeError, ValueError):
            self.equipment_id = 0
        self.lang = str(cfg.get("lang", "zh_cn") or "zh_cn").strip()
        self.timeout_s = float(cfg.get("request_timeout_s", 10.0) or 10.0)
        raw_upload_dir = (
            os.environ.get("ARMCAFE_UPLOAD_DIR")
            or str(cfg.get("upload_dir", ""))
        ).strip()
        self._configured_upload_dir: Path | None = Path(raw_upload_dir) if raw_upload_dir else None

        self._equipment_auto_discovered: bool = False
        self._token: str = ""
        self._mobile: str = ""
        self._token_expires_at: float = 0.0

    @property
    def configured(self) -> bool:
        with self._lock:
            return bool(self.account and self.password)

    def reconfigure(
        self,
        *,
        account: str | None = None,
        password: str | None = None,
        corp_uuid: str | None = None,
        wxmini_admin_token: str | None = None,
        equipment_id: int | None = None,
        lang: str | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            creds_changed = False
            if account is not None:
                new_acc = str(account).strip()
                if new_acc and new_acc != self.account:
                    self.account = new_acc
                    creds_changed = True
            if password is not None:
                new_pwd = str(password).strip()
                if new_pwd and new_pwd != self.password:
                    self.password = new_pwd
                    creds_changed = True
            if corp_uuid is not None:
                new_corp = str(corp_uuid).strip()
                if new_corp:
                    self.corp_uuid = new_corp
            if wxmini_admin_token is not None:
                new_tok = str(wxmini_admin_token).strip()
                if new_tok:
                    self.wxmini_admin_token = new_tok
            if equipment_id is not None and str(equipment_id).strip() != "":
                eq_val = int(equipment_id)
                if eq_val > 0:
                    self.equipment_id = eq_val
                    self._equipment_auto_discovered = False
            if lang is not None and str(lang).strip():
                self.lang = str(lang).strip()
            if creds_changed:
                self._cred_epoch += 1
                self._token = ""
                self._mobile = ""
                self._token_expires_at = 0.0
                if self._equipment_auto_discovered and equipment_id is None:
                    self.equipment_id = 0
                    self._equipment_auto_discovered = False
            return self.config_summary()

    def config_summary(self) -> dict[str, Any]:
        with self._lock:
            return {
                "base_url_configured": bool(self.base_url),
                "account_configured": bool(self.account),
                "corp_uuid_configured": bool(self.corp_uuid),
                "wxmini_admin_token_configured": bool(self.wxmini_admin_token),
                "configured": bool(self.account and self.password),
                "equipment_id": self.equipment_id,
                "lang": self.lang,
                "authenticated": bool(self._token and self._clock() < self._token_expires_at),
            }

    def _http_post(self, path: str, payload: dict[str, Any], headers: dict[str, str]) -> dict[str, Any]:
        with self._lock:
            base_url = self.base_url
            timeout_s = self.timeout_s
        url = f"{base_url}{path}"
        if self._requester is not None:
            return self._requester(url, payload, headers, timeout_s)
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        req = Request(
            url,
            data=body,
            headers={"Content-Type": "application/json", **headers},
            method="POST",
        )
        try:
            with urlopen(req, timeout=timeout_s) as resp:
                raw = resp.read().decode("utf-8")
        except HTTPError as exc:
            raise CoffeeApiError(f"HTTP {exc.code} calling {path}", code=exc.code) from exc
        except URLError as exc:
            raise CoffeeApiError(f"network error calling {path}") from exc
        try:
            data = json.loads(raw)
        except json.JSONDecodeError as exc:
            raise CoffeeApiError(f"invalid JSON response from {path}") from exc
        if not isinstance(data, dict):
            raise CoffeeApiError(f"unexpected response type from {path}: {type(data).__name__}")
        return data

    def _http_post_multipart(
        self,
        path: str,
        *,
        field_name: str,
        filename: str,
        content: bytes,
        content_type: str,
        headers: dict[str, str],
    ) -> dict[str, Any]:
        with self._lock:
            base_url = self.base_url
            timeout_s = self.timeout_s
        url = f"{base_url}{path}"
        boundary = f"----ArmCafeBoundary{uuid.uuid4().hex}"
        safe_filename = filename.replace('"', "_").replace("\r", "").replace("\n", "")
        parts = [
            f"--{boundary}\r\n".encode("utf-8"),
            (
                f'Content-Disposition: form-data; name="{field_name}"; '
                f'filename="{safe_filename}"\r\n'
            ).encode("utf-8"),
            f"Content-Type: {content_type}\r\n\r\n".encode("utf-8"),
            content,
            f"\r\n--{boundary}--\r\n".encode("utf-8"),
        ]
        body = b"".join(parts)
        req_headers = {
            "Content-Type": f"multipart/form-data; boundary={boundary}",
            **headers,
        }
        if self._multipart_requester is not None:
            return self._multipart_requester(url, body, req_headers, timeout_s)
        req = Request(url, data=body, headers=req_headers, method="POST")
        try:
            with urlopen(req, timeout=timeout_s) as resp:
                raw = resp.read().decode("utf-8")
        except HTTPError as exc:
            raise CoffeeApiError(f"HTTP {exc.code} uploading to {path}", code=exc.code) from exc
        except URLError as exc:
            raise CoffeeApiError(f"network error uploading to {path}") from exc
        try:
            data = json.loads(raw)
        except json.JSONDecodeError as exc:
            raise CoffeeApiError(f"invalid JSON response from {path}") from exc
        if not isinstance(data, dict):
            raise CoffeeApiError(f"unexpected response type from {path}: {type(data).__name__}")
        return data

    def login(self, *, force: bool = False) -> dict[str, Any]:
        with self._lock:
            if not force and self._token and self._clock() < self._token_expires_at - 60.0:
                return {
                    "token": self._token,
                    "corpUUID": self.corp_uuid,
                    "mobile": self._mobile,
                }
        with self._auth_lock:
            with self._lock:
                if not force and self._token and self._clock() < self._token_expires_at - 60.0:
                    return {
                        "token": self._token,
                        "corpUUID": self.corp_uuid,
                        "mobile": self._mobile,
                    }
                if not self.account or not self.password:
                    raise CoffeeApiError("coffee account and password are not configured")
                account = self.account
                password = self.password
                epoch = self._cred_epoch
            data = self._http_post(
                "/user/auth/login",
                {"account": account, "password": password},
                {},
            )
            if data.get("code") != 200:
                raise CoffeeApiError(
                    f"login failed (code={data.get('code')})",
                    code=data.get("code"),
                    payload=data,
                )
            result = data.get("result") or {}
            token = str(result.get("token", "")).strip()
            if not token:
                raise CoffeeApiError("login response missing result.token", payload=data)
            expire_s = float(result.get("expire", 86400) or 86400)
            with self._lock:
                if self._cred_epoch == epoch:
                    self._token = token
                    self._mobile = str(result.get("mobile", "")).strip()
                    if not self.corp_uuid and result.get("corpUUID"):
                        self.corp_uuid = str(result["corpUUID"]).strip()
                    self._token_expires_at = self._clock() + max(60.0, expire_s)
            return result

    def _ensure_user_token(self, *, force: bool = False) -> tuple[str, str]:
        with self._lock:
            need_login = force or not self._token or self._clock() >= self._token_expires_at - 60.0
        if need_login:
            self.login(force=force)
        with self._lock:
            return self._token, self._mobile

    def _call(self, path: str, payload: dict[str, Any], *, sign: bool = True) -> dict[str, Any]:
        for attempt in range(2):
            token, secret = self._ensure_user_token(force=False)
            body = dict(payload)
            if sign:
                body["sign"] = compute_md5_sign(body, secret)
            else:
                body.pop("sign", None)
            data = self._http_post(path, body, {"Access-Token": token})
            code = data.get("code")
            if code == 200:
                return data
            # Token expired or unauthorized: refresh once and retry.
            if attempt == 0 and code in (401, 403):
                self.login(force=True)
                continue
            raise CoffeeApiError(
                f"{path} failed (code={code})",
                code=code,
                payload=data,
            )
        raise CoffeeApiError(f"{path} failed after token refresh")

    def _call_portal(
        self,
        path: str,
        payload: dict[str, Any],
        *,
        include_app_code: bool = True,
    ) -> dict[str, Any]:
        """Invoke ArmCafe web-portal JSON endpoints (no MD5 sign)."""
        body = dict(payload)
        if include_app_code and "appCode" not in body:
            body["appCode"] = PORTAL_APP_CODE

        for attempt in range(2):
            token, _ = self._ensure_user_token(force=False)
            data = self._http_post(path, body, {"Access-Token": token})
            code = data.get("code")
            if code == 200:
                return data
            if attempt == 0 and code in (401, 403):
                self.login(force=True)
                continue
            raise CoffeeApiError(f"{path} failed (code={code})", code=code, payload=data)
        raise CoffeeApiError(f"{path} failed after token refresh")

    def _require_corp(self, corp_uuid: str | None = None) -> str:
        with self._lock:
            corp = (corp_uuid if corp_uuid is not None else self.corp_uuid).strip()
        if not corp and self.configured:
            self.login(force=False)
            with self._lock:
                corp = self.corp_uuid.strip()
        if not corp:
            raise CoffeeApiError(
                "corp_uuid is required (configure coffee.corp_uuid or log in first)",
                code=409,
            )
        return corp

    def resolve_equipment_id(self, equipment_id: int | None = None) -> int:
        """Resolve the configured or automatically discovered device once for an operation."""
        return self._require_target(equipment_id=equipment_id)[1]

    def _require_target(self, corp_uuid: str | None = None, equipment_id: int | None = None) -> tuple[str, int]:
        with self._lock:
            corp = (corp_uuid if corp_uuid is not None else self.corp_uuid).strip()
            eq_id = int(equipment_id) if equipment_id is not None else int(self.equipment_id)
            epoch = self._cred_epoch
        if not corp and self.configured:
            # Attempt login once to populate corpUUID from account profile.
            self.login(force=False)
            with self._lock:
                corp = self.corp_uuid.strip()
                epoch = self._cred_epoch
        if not corp:
            raise CoffeeApiError(
                "corp_uuid is required (configure coffee.corp_uuid or log in first)",
                code=409,
            )
        if eq_id <= 0 and equipment_id is None and self.configured:
            equipments = self.query_equipments(corp_uuid=corp, page_num=1, page_size=2)
            if len(equipments) == 1 and isinstance(equipments[0], dict):
                raw_id = (
                    equipments[0].get("id")
                    if equipments[0].get("id") is not None
                    else equipments[0].get("equipmentId")
                )
                try:
                    discovered = int(raw_id) if raw_id is not None else 0
                except (TypeError, ValueError):
                    discovered = 0
                if discovered > 0:
                    eq_id = discovered
                    with self._lock:
                        if self._cred_epoch == epoch and self.equipment_id <= 0:
                            self.equipment_id = discovered
                            self._equipment_auto_discovered = True
            elif len(equipments) > 1:
                raise CoffeeApiError(
                    "multiple coffee equipments found; configure coffee.equipment_id explicitly",
                    code=409,
                )
            else:
                raise CoffeeApiError(
                    "no coffee equipment found for this account; configure coffee.equipment_id",
                    code=409,
                )
        if eq_id <= 0:
            raise CoffeeApiError("equipment_id must be a positive integer", code=409)
        return corp, eq_id

    @staticmethod
    def _extract_list(result: Any) -> list[dict[str, Any]]:
        if isinstance(result, list):
            return result
        if isinstance(result, dict):
            for key in ("list", "records", "rows"):
                if isinstance(result.get(key), list):
                    return result[key]
        return []

    # ------------------------------------------------------------------ #
    # Core ordering / state / menu APIs
    # ------------------------------------------------------------------ #

    def query_equipments(
        self,
        *,
        corp_uuid: str | None = None,
        include_sub_corp: int = 0,
        page_num: int = 1,
        page_size: int = 20,
    ) -> list[dict[str, Any]]:
        corp = self._require_corp(corp_uuid)
        data = self._call(
            "/armCafe/equipment/queryPage",
            {
                "corpUUID": corp,
                "includeSubCorp": int(include_sub_corp),
                "pageNum": int(page_num),
                "pageSize": int(page_size),
            },
            sign=True,
        )
        return self._extract_list(data.get("result"))

    def query_menu(
        self,
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
        state: int = 1,
    ) -> list[dict[str, Any]]:
        corp, eq_id = self._require_target(corp_uuid, equipment_id)
        data = self._call(
            "/armbot/armCafe/makeConfig/queryList",
            {"corpUUID": corp, "equipmentId": eq_id, "state": int(state)},
            sign=True,
        )
        return self._extract_list(data.get("result"))

    def set_menu_sale_state(self, menu_id: int, *, on_sale: bool) -> None:
        """Update a device menu item using the portal's current configuration record.

        Note: the portal API requires submitting the full row on update, so this is
        a read-modify-write without optimistic locking; concurrent edits to other
        fields on the same row between queryPage and update can be overwritten.
        """
        corp, equipment = self._require_target()
        target = {"corp_uuid": corp, "equipment_id": equipment}
        source = self.query_menu(**target, state=int(not on_sale))
        item = next((
            row for row in source
            if isinstance(row, dict) and str(row.get("makeConfigId") or row.get("id")) == str(menu_id)
        ), None)
        if item is None or not item.get("mcUUID"):
            raise ValueError("Drink is no longer in the selected menu; refresh and select again")
        mc_uuid = item["mcUUID"]
        expected = "OFF" if on_sale else "ON"
        status = "ON" if on_sale else "OFF"
        for page in range(1, 101):
            response = self._call_portal(
                "/armbot/makeConfig/queryPage",
                {"corpUUID": corp, "equipmentId": equipment, "pageNum": page, "pageSize": 100},
                include_app_code=False,
            )
            result = response.get("result")
            rows = self._extract_list(result)
            for row in rows:
                if not isinstance(row, dict) or row.get("mcUUID") != mc_uuid or row.get("corpUUID") != corp:
                    continue
                if row.get("status") != expected:
                    raise ValueError("Drink sale state changed; refresh and select again")
                # The portal switch submits the existing row, replacing only status.
                self._call_portal(
                    "/armbot/makeConfig/update",
                    {**row, "status": status},
                    include_app_code=False,
                )
                return
            if not isinstance(result, dict) or not result.get("hasNextPage"):
                break
        raise ValueError("Drink configuration was not found for this device")

    def is_busy(
        self,
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
    ) -> dict[str, Any]:
        corp, eq_id = self._require_target(corp_uuid, equipment_id)
        data = self._call(
            "/order/place/isBusy",
            {"corpUUID": corp, "equipmentId": eq_id},
            sign=True,
        )
        result = data.get("result")
        if not isinstance(result, dict) or result.get("status") is None or isinstance(result.get("status"), bool):
            return {
                "status": 0,
                "status_label": "unknown",
                "busy": False,
                "idle": False,
                "online": False,
                "unknown": True,
                "message": (
                    (result.get("message") if isinstance(result, dict) else None)
                    or data.get("message")
                    or "missing machine status"
                ),
                "raw": result if isinstance(result, dict) else {},
            }
        try:
            status_code = int(result["status"])
        except (TypeError, ValueError):
            return {
                "status": 0,
                "status_label": "unknown",
                "busy": False,
                "idle": False,
                "online": False,
                "unknown": True,
                "message": result.get("message") or data.get("message") or "invalid machine status",
                "raw": result,
            }
        return {
            "status": status_code,
            "status_label": BUSY_STATUS_DESCRIPTIONS.get(status_code, f"status_{status_code}"),
            "busy": status_code == 423,
            "idle": status_code == 200,
            "online": status_code not in (410, 500),
            "message": result.get("message") or data.get("message") or "",
            "raw": result,
        }

    def create_order(
        self,
        items: list[dict[str, Any]],
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
        lang: str | None = None,
        app_code: str | None = None,
        device_sn: str | None = None,
        user_id: int | None = None,
        device_type: str | None = None,
        table_id: str | None = None,
    ) -> dict[str, Any]:
        corp, eq_id = self._require_target(corp_uuid, equipment_id)
        if not items:
            raise ValueError("items must be a non-empty list")
        total_price = round(sum(float(item.get("sum", 0.0)) for item in items), 2)
        payload: dict[str, Any] = {
            "totalPrice": total_price,
            "items": items,
            "corpUUID": corp,
            "equipmentId": eq_id,
            "lang": (lang or self.lang or "zh_cn"),
        }
        if app_code:
            payload["appCode"] = str(app_code)
        if device_sn:
            payload["deviceSn"] = str(device_sn)
        if user_id is not None:
            payload["userId"] = int(user_id)
        if device_type:
            payload["deviceType"] = str(device_type)
        if table_id:
            payload["tableID"] = str(table_id)
        # Per ArmCafe API specification, /order/place/create does NOT take MD5 sign.
        data = self._call("/order/place/create", payload, sign=False)
        return data.get("result") or {}

    def query_order_payment_status(
        self,
        order_uuid: str,
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
        device_sn: str | None = None,
        lang: str | None = None,
        sign: bool = False,
    ) -> dict[str, Any]:
        """Poll vendor cloud payment status (`POST /api/order/place/status`, spec §4.1)."""
        corp, eq_id = self._require_target(corp_uuid, equipment_id)
        ouid = str(order_uuid or "").strip()
        if not ouid:
            raise ValueError("order_uuid is required")
        payload: dict[str, Any] = {
            "corpUUID": corp,
            "equipmentId": eq_id,
            "orderUUID": ouid,
            "lang": (lang or self.lang or "zh_cn"),
        }
        if device_sn and str(device_sn).strip():
            payload["deviceSn"] = str(device_sn).strip()
        data = self._call("/order/place/status", payload, sign=sign)
        return data.get("result") or {}

    def query_otd_status(
        self,
        otd_uuid: str,
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
    ) -> dict[str, Any]:
        corp, eq_id = self._require_target(corp_uuid, equipment_id)
        if not str(otd_uuid).strip():
            raise ValueError("otd_uuid is required")
        data = self._call(
            "/order/place/otdstatus",
            {"corpUUID": corp, "equipmentId": eq_id, "otdUUID": str(otd_uuid).strip()},
            sign=True,
        )
        return data.get("result") or {}

    # ------------------------------------------------------------------ #
    # Portal O&M: Device detail, status & operations
    # ------------------------------------------------------------------ #

    def query_equipment_detail(self, *, equipment_id: int | None = None) -> dict[str, Any]:
        _, eq_id = self._require_target(equipment_id=equipment_id)
        data = self._call_portal("/armCafe/equipment/queryDetail", {"id": eq_id})
        return data.get("result") or {}

    def get_current_status(self, *, equipment_id: int | None = None) -> dict[str, Any]:
        _, eq_id = self._require_target(equipment_id=equipment_id)
        data = self._call_portal("/armCafe/equipment/getCurrentStatus", {"id": eq_id})
        result = data.get("result")
        if isinstance(result, dict):
            raw_status = result.get("status")
            try:
                status_int = int(raw_status) if raw_status is not None else None
            except (TypeError, ValueError):
                status_int = None
            out = dict(result)
            if status_int is not None:
                out["status_label"] = DEVICE_STATUS_DESCRIPTIONS.get(status_int, f"status_{status_int}")
            return out
        try:
            status_int = int(result) if result is not None else None
        except (TypeError, ValueError):
            status_int = None
        return {
            "status": status_int if status_int is not None else result,
            "status_label": (
                DEVICE_STATUS_DESCRIPTIONS.get(status_int, f"status_{status_int}")
                if status_int is not None
                else "unknown"
            ),
        }

    def get_unit_door_status(self, *, equipment_id: int | None = None) -> dict[str, Any]:
        _, eq_id = self._require_target(equipment_id=equipment_id)
        data = self._call_portal("/armCafe/operate/unitDoorStatus", {"id": eq_id})
        result = data.get("result")
        return result if isinstance(result, dict) else {"result": result}

    def operate_device(self, operation: str, *, equipment_id: int | None = None) -> dict[str, Any]:
        if operation not in SIMPLE_DEVICE_OPERATIONS:
            raise ValueError(f"unsupported device operation: {operation}")
        _, eq_id = self._require_target(equipment_id=equipment_id)
        data = self._call_portal(f"/armCafe/operate/{operation}", {"id": eq_id})
        return {"operation": operation, "equipment_id": eq_id, "result": data.get("result")}

    def zero_init(self, *, equipment_id: int | None = None) -> dict[str, Any]:
        _, eq_id = self._require_target(equipment_id=equipment_id)
        data = self._call_portal("/armCafe/operate/zeroInit", {"id": eq_id}, include_app_code=False)
        return {"operation": "zeroInit", "equipment_id": eq_id, "result": data.get("result")}

    def control_unit_door(self, action: str, *, equipment_id: int | None = None) -> dict[str, Any]:
        door_action = str(action or "").strip().lower()
        if door_action not in ("open", "close"):
            raise ValueError("door action must be 'open' or 'close'")
        _, eq_id = self._require_target(equipment_id=equipment_id)
        data = self._call_portal("/armCafe/operate/unitDoor", {"id": eq_id, "action": door_action})
        return {
            "operation": "unitDoor",
            "action": door_action,
            "equipment_id": eq_id,
            "result": data.get("result"),
        }

    def pump_clean(self, pumps: list[dict[str, Any]], *, equipment_id: int | None = None) -> dict[str, Any]:
        if not isinstance(pumps, list) or not pumps:
            raise ValueError("pumps must be a non-empty list of {id, seconds}")
        normalized: list[dict[str, int]] = []
        for entry in pumps:
            if not isinstance(entry, dict):
                raise ValueError("each pump entry must be an object with id and seconds")
            pid = int(entry.get("id", 0))
            secs = int(entry.get("seconds", 0))
            if pid < 1:
                raise ValueError("pump id must be a positive integer >= 1")
            if secs < 1 or secs > 300:
                raise ValueError("pump clean seconds must be within [1, 300]")
            normalized.append({"id": pid, "seconds": secs})
        _, eq_id = self._require_target(equipment_id=equipment_id)
        data = self._call_portal("/armCafe/operate/pumpclean", {"id": eq_id, "pumps": normalized})
        return {
            "operation": "pumpclean",
            "equipment_id": eq_id,
            "pumps": normalized,
            "result": data.get("result"),
        }

    def set_welcome(
        self,
        *,
        is_welcome: bool,
        project: str = "",
        make_delay: int = 0,
        welcome_delay: int = 0,
        equipment_id: int | None = None,
    ) -> dict[str, Any]:
        _, eq_id = self._require_target(equipment_id=equipment_id)
        if make_delay < 0 or make_delay > 3600:
            raise ValueError("make_delay must be within [0, 3600]")
        if welcome_delay < 0 or welcome_delay > 3600:
            raise ValueError("welcome_delay must be within [0, 3600]")
        payload = {
            "equipmentId": eq_id,
            "isWelcome": bool(is_welcome),
            "project": str(project or ""),
            "makeDelay": int(make_delay),
            "welcomeDelay": int(welcome_delay),
        }
        data = self._call_portal("/armCafe/operate/setWelcome", payload)
        return {"operation": "setWelcome", "equipment_id": eq_id, "result": data.get("result")}

    def try_make(
        self,
        *,
        incafe_make_config_id: int,
        name: str = "",
        size: str = "",
        bean_type: str = "",
        flower: str = "",
        equipment_id: int | None = None,
    ) -> dict[str, Any]:
        _, eq_id = self._require_target(equipment_id=equipment_id)
        cfg_id = int(incafe_make_config_id)
        if cfg_id < 1:
            raise ValueError("incafe_make_config_id must be a positive integer >= 1")
        payload = {
            "id": eq_id,
            "incafeMakeConfigId": cfg_id,
            "name": str(name or ""),
            "size": str(size or ""),
            "beanType": str(bean_type or ""),
            "flower": str(flower or ""),
        }
        data = self._call_portal("/armCafe/operate/tryMake", payload)
        return {"operation": "tryMake", "equipment_id": eq_id, "result": data.get("result")}

    # ------------------------------------------------------------------ #
    # Portal O&M: Materials & inventory
    # ------------------------------------------------------------------ #

    def query_materials(
        self,
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
    ) -> list[dict[str, Any]]:
        corp, eq_id = self._require_target(corp_uuid, equipment_id)
        data = self._call_portal(
            "/armbot/equipment/material/queryList",
            {"equipmentId": eq_id, "corpUUID": corp},
        )
        result = data.get("result")
        if isinstance(result, dict) and isinstance(result.get("materialList"), list):
            return result["materialList"]
        return self._extract_list(result)

    def update_material_remain(
        self,
        *,
        material_id: int,
        remain: float,
        alert_threshold: float,
        total: float,
        stop_threshold: float | None = None,
        count_way: int | None = None,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
    ) -> dict[str, Any]:
        corp, eq_id = self._require_target(corp_uuid, equipment_id)
        mid = int(material_id)
        if mid < 1:
            raise ValueError("material_id must be a positive integer >= 1")
        if remain < 0 or alert_threshold < 0 or total < 0:
            raise ValueError("remain, alert_threshold, and total must be >= 0")
        payload: dict[str, Any] = {
            "id": mid,
            "equipmentId": eq_id,
            "corpUUID": corp,
            "remain": remain,
            "alertThreshold": alert_threshold,
            "total": total,
        }
        # Portal omits stopThreshold when countWay == 20.
        if stop_threshold is not None and count_way != 20:
            if stop_threshold < 0:
                raise ValueError("stop_threshold must be >= 0")
            payload["stopThreshold"] = stop_threshold
        data = self._call_portal("/inCafe/material/updateRemain", payload)
        return {"material_id": mid, "equipment_id": eq_id, "result": data.get("result")}

    def init_equipment_materials(self, *, equipment_id: int | None = None) -> dict[str, Any]:
        _, eq_id = self._require_target(equipment_id=equipment_id)
        data = self._call_portal("/inCafe/material/initEquipment", {"id": eq_id})
        return {"equipment_id": eq_id, "result": data.get("result")}

    def delete_material(self, material_id: int) -> dict[str, Any]:
        mid = int(material_id)
        if mid < 1:
            raise ValueError("material_id must be a positive integer >= 1")
        data = self._call_portal("/inCafe/material/deleteMaterial", {"id": mid})
        return {"material_id": mid, "result": data.get("result")}

    def save_material(self, material_payload: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(material_payload, dict) or not material_payload:
            raise ValueError("material_payload must be a non-empty object")
        data = self._call_portal("/inCafe/material/save", dict(material_payload))
        return {"result": data.get("result")}

    # ------------------------------------------------------------------ #
    # Portal O&M: Order management
    # ------------------------------------------------------------------ #

    def query_orders(
        self,
        *,
        page_num: int = 1,
        page_size: int = 20,
        filters: dict[str, Any] | None = None,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
    ) -> dict[str, Any]:
        corp, eq_id = self._require_target(corp_uuid, equipment_id)
        payload: dict[str, Any] = {
            "equipmentId": eq_id,
            "corpUUID": corp,
            "pageNum": int(page_num),
            "pageSize": int(page_size),
        }
        if isinstance(filters, dict):
            for k, v in filters.items():
                if k not in ("appCode", "equipmentId", "corpUUID", "pageNum", "pageSize") and v is not None:
                    payload[k] = v
        data = self._call_portal("/order/tradeDetail/queryPage", payload)
        result = data.get("result")
        items = self._extract_list(result)
        total = result.get("total", len(items)) if isinstance(result, dict) else len(items)
        return {"total": total, "count": len(items), "orders": items}

    def operate_order(
        self,
        operation: str,
        otd_uuid: str,
        *,
        corp_uuid: str | None = None,
    ) -> dict[str, Any]:
        if operation not in ORDER_OPERATIONS:
            raise ValueError(f"unsupported order operation: {operation}")
        uid = str(otd_uuid or "").strip()
        if not uid:
            raise ValueError("otd_uuid is required")
        corp = self._require_corp(corp_uuid)
        data = self._call_portal(
            f"/order/tradeDetail/{operation}",
            {"otdUUID": uid, "corpUUID": corp},
        )
        return {"operation": operation, "otd_uuid": uid, "result": data.get("result")}

    def update_order_memo(
        self,
        otd_uuid: str,
        memo: str,
        *,
        corp_uuid: str | None = None,
    ) -> dict[str, Any]:
        uid = str(otd_uuid or "").strip()
        if not uid:
            raise ValueError("otd_uuid is required")
        corp = self._require_corp(corp_uuid)
        data = self._call_portal(
            "/order/tradeDetail/updateMemo",
            {"otdUUID": uid, "memo": str(memo or ""), "corpUUID": corp},
        )
        return {"otd_uuid": uid, "result": data.get("result")}

    def refund_order(
        self,
        order_uuid: str,
        otd_uuid: str,
        *,
        refund_type: str = "ITEM",
        corp_uuid: str | None = None,
    ) -> dict[str, Any]:
        ouid = str(order_uuid or "").strip()
        tuid = str(otd_uuid or "").strip()
        if not ouid or not tuid:
            raise ValueError("order_uuid and otd_uuid are required")
        corp = self._require_corp(corp_uuid)
        data = self._call_portal(
            "/order/tradeDetail/refund",
            {
                "corpUUID": corp,
                "orderUUID": ouid,
                "otdUUID": tuid,
                "refundType": str(refund_type or "ITEM").strip() or "ITEM",
            },
        )
        return {"order_uuid": ouid, "otd_uuid": tuid, "result": data.get("result")}

    # ------------------------------------------------------------------ #
    # Portal O&M: Custom print image upload
    # ------------------------------------------------------------------ #

    def upload_print_image(
        self,
        *,
        file_path: str | None = None,
        image_base64: str | None = None,
        filename: str | None = None,
    ) -> str:
        if not file_path and not image_base64:
            raise ValueError("either file_path or image_base64 is required")
        if file_path:
            env_dir = os.environ.get("ARMCAFE_UPLOAD_DIR", "").strip()
            if env_dir:
                allowed_dirs: tuple[Path, ...] = (Path(env_dir),)
            elif self._configured_upload_dir is not None:
                allowed_dirs = (self._configured_upload_dir,)
            else:
                allowed_dirs = (
                    Path(tempfile.gettempdir()) / DEFAULT_UPLOAD_SUBDIR,
                    Path("/tmp") / DEFAULT_UPLOAD_SUBDIR,
                )
            p = _resolve_upload_path(str(file_path), allowed_dirs)
            if not p.is_file():
                raise ValueError(f"print image file not found: {file_path}")
            with p.open("rb") as image:
                raw_bytes = image.read(MAX_PRINT_IMAGE_BYTES)
            inferred_name = filename or p.name
        else:
            b64_str = str(image_base64 or "").strip()
            if "," in b64_str and b64_str.lower().startswith("data:"):
                b64_str = b64_str.split(",", 1)[1]
            max_encoded_length = 4 * ((MAX_PRINT_IMAGE_BYTES + 1) // 3)
            if len(b64_str) > max_encoded_length:
                raise ValueError("print image size must be strictly less than 2MB")
            try:
                raw_bytes = base64.b64decode(b64_str, validate=True)
            except Exception as exc:
                raise ValueError("invalid image_base64 payload") from exc
            inferred_name = filename

        if not raw_bytes:
            raise ValueError("print image is empty")
        if len(raw_bytes) >= MAX_PRINT_IMAGE_BYTES:
            raise ValueError("print image size must be strictly less than 2MB")

        content_type, safe_name = _detect_image_type(raw_bytes, inferred_name)

        with self._lock:
            admin_token = self.wxmini_admin_token
        primary_token = admin_token or self._ensure_user_token(force=False)[0]

        primary_error: Exception | None = None
        try:
            data = self._http_post_multipart(
                "/wxmini/file/upload?fileType=printImage",
                field_name="file",
                filename=safe_name,
                content=raw_bytes,
                content_type=content_type,
                headers={"Access-Token": primary_token},
            )
            if data.get("code") == 200:
                url = _extract_uploaded_url(data)
                if url:
                    return url
            primary_error = CoffeeApiError(
                f"/wxmini/file/upload failed (code={data.get('code')})",
                code=data.get("code"),
                payload=data,
            )
        except CoffeeApiError as exc:
            primary_error = exc

        # Fallback to /armCafe/file/upload with standard user Access-Token.
        user_token, _ = self._ensure_user_token(force=False)
        fallback_data = self._http_post_multipart(
            "/armCafe/file/upload",
            field_name="file",
            filename=safe_name,
            content=raw_bytes,
            content_type=content_type,
            headers={"Access-Token": user_token},
        )
        if fallback_data.get("code") == 200:
            url = _extract_uploaded_url(fallback_data)
            if url:
                return url
        if primary_error is not None:
            raise CoffeeApiError(
                f"print image upload failed (code={fallback_data.get('code')})",
                code=fallback_data.get("code"),
                payload=fallback_data,
            ) from primary_error
        raise CoffeeApiError("print image upload response missing image URL", payload=fallback_data)

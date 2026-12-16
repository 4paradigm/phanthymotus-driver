"""HTTPS REST client for the ArmBot / ArmCafe cloud coffee machine API."""

from __future__ import annotations

import hashlib
import json
import os
import threading
import time
from typing import Any, Callable
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

DEFAULT_BASE_URL = "https://coffee.qarmbot.cn/api"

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


class CoffeeApiError(RuntimeError):
    """Raised when the ArmCafe cloud API returns an error or transport failure."""

    def __init__(self, message: str, *, code: int | None = None, payload: Any = None):
        super().__init__(message)
        self.code = code
        self.payload = payload


def compute_md5_sign(params: dict[str, Any], secret: str) -> str:
    """Compute ArmCafe MD5 signature: md5(f'{secret}&{k=v&...}&{secret}').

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


class CoffeeApiClient:
    """Thread-safe ArmCafe REST client with token caching and MD5 signing."""

    def __init__(
        self,
        config: dict[str, Any] | None = None,
        *,
        requester: Callable[[str, dict[str, Any], dict[str, str], float], dict[str, Any]] | None = None,
        clock: Callable[[], float] = time.time,
    ):
        cfg = (config or {}).get("coffee", config or {})
        self._lock = threading.RLock()
        self._auth_lock = threading.Lock()
        self._cred_epoch = 0
        self._requester = requester
        self._clock = clock

        self.base_url = (
            os.environ.get("ARMCAFE_API_BASE_URL")
            or str(cfg.get("base_url", DEFAULT_BASE_URL))
        ).strip().rstrip("/")
        self.account = (os.environ.get("ARMCAFE_ACCOUNT") or str(cfg.get("account", ""))).strip()
        self.password = (os.environ.get("ARMCAFE_PASSWORD") or str(cfg.get("password", ""))).strip()
        self.corp_uuid = (os.environ.get("ARMCAFE_CORP_UUID") or str(cfg.get("corp_uuid", ""))).strip()
        env_eq = os.environ.get("ARMCAFE_EQUIPMENT_ID", "").strip()
        raw_eq = env_eq if env_eq else cfg.get("equipment_id", 0)
        try:
            self.equipment_id = int(raw_eq) if raw_eq not in (None, "") else 0
        except (TypeError, ValueError):
            self.equipment_id = 0
        self.lang = str(cfg.get("lang", "zh_cn") or "zh_cn").strip()
        self.timeout_s = float(cfg.get("request_timeout_s", 10.0) or 10.0)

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
        base_url: str | None = None,
        account: str | None = None,
        password: str | None = None,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
        lang: str | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            creds_changed = False
            if base_url is not None and str(base_url).strip():
                self.base_url = str(base_url).strip().rstrip("/")
                creds_changed = True
            if account is not None:
                new_acc = str(account).strip()
                if new_acc != self.account:
                    self.account = new_acc
                    creds_changed = True
            if password is not None:
                new_pwd = str(password).strip()
                if new_pwd != self.password:
                    self.password = new_pwd
                    creds_changed = True
            if corp_uuid is not None:
                self.corp_uuid = str(corp_uuid).strip()
            if equipment_id is not None:
                self.equipment_id = int(equipment_id)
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
                    raise CoffeeApiError("coffee.account and coffee.password are required to authenticate")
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

    def _call(self, path: str, payload: dict[str, Any], *, sign: bool = True) -> dict[str, Any]:
        for attempt in range(2):
            with self._lock:
                need_login = not self._token or self._clock() >= self._token_expires_at - 60.0
            if need_login:
                self.login(force=False)
            with self._lock:
                token = self._token
                secret = self._mobile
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

    def query_equipments(
        self,
        *,
        corp_uuid: str | None = None,
        include_sub_corp: int = 0,
        page_num: int = 1,
        page_size: int = 20,
    ) -> list[dict[str, Any]]:
        with self._lock:
            corp = (corp_uuid if corp_uuid is not None else self.corp_uuid).strip()
        if not corp and self.configured:
            self.login(force=False)
            with self._lock:
                corp = self.corp_uuid.strip()
        if not corp:
            raise CoffeeApiError("corp_uuid is required to query equipments")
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
        result = data.get("result") or {}
        status_code = int(result.get("status", 200))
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
    ) -> dict[str, Any]:
        corp, eq_id = self._require_target(corp_uuid, equipment_id)
        if not items:
            raise ValueError("items must be a non-empty list")
        total_price = round(sum(float(item.get("sum", 0.0)) for item in items), 2)
        payload = {
            "totalPrice": total_price,
            "items": items,
            "corpUUID": corp,
            "equipmentId": eq_id,
            "lang": (lang or self.lang or "zh_cn"),
        }
        # Per ArmCafe API specification, /order/place/create does NOT take MD5 sign.
        data = self._call("/order/place/create", payload, sign=False)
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

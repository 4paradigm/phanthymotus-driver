"""ArmCafe cloud coffee machine plugin (coffee_maker, coffee_ops)."""

from __future__ import annotations

import contextlib
import hmac
import json
import math
import os
import ssl
import tempfile
import threading
import time
import uuid
from pathlib import Path
from urllib.parse import urlsplit
from typing import Any, Callable, Collection, Iterator

from common.payment_grant import PaymentGrantError, PaymentGrantVerifier, compute_quote_hash
from common.snapshot_archive import AdmittedAction, CompletionGate, acp_notify

if __package__:
    from .coffee_client import (  # noqa: TID252
        BUSY_STATUS_DESCRIPTIONS,
        PORTAL_APP_CODE,
        CoffeeApiClient,
        CoffeeApiError,
        parse_equipment_id,
        parse_order_payment_status,
        yuan_to_fen,
    )
    from .coffee_ops import dispatch_ops
    from .coffee_schemas import build_coffee_tools
else:
    from coffee_client import (  # type: ignore[no-redef]
        BUSY_STATUS_DESCRIPTIONS,
        PORTAL_APP_CODE,
        CoffeeApiClient,
        CoffeeApiError,
        parse_equipment_id,
        parse_order_payment_status,
        yuan_to_fen,
    )
    from coffee_ops import dispatch_ops  # type: ignore[no-redef]
    from coffee_schemas import build_coffee_tools  # type: ignore[no-redef]

TERMINAL_FAILURE_STATES = {"FAIL", "FAILED", "ERROR", "CANCEL", "CANCELED", "CANCELLED", "ABORTED"}
_CONFIG_KEYS = (
    "account",
    "password",
    "corp_uuid",
    "wxmini_admin_token",
    "equipment_id",
    "lang",
    "ops_password",
)
_START_FORBIDDEN_CONFIG_KEYS = (*_CONFIG_KEYS, "price_overrides_json")


def validate_acp_config() -> None:
    """Check the local prerequisites for verified ACP completion callbacks."""
    url = urlsplit(os.environ.get("AGENT_CORE_URL", "https://localhost:15678"))
    if url.scheme != "https" or not url.hostname:
        raise ValueError("ACP completion requires an HTTPS AGENT_CORE_URL")
    cert = os.environ.get("AGENT_CORE_CA_CERT", "").strip()
    if not cert:
        raise ValueError("ACP completion requires AGENT_CORE_CA_CERT")
    try:
        ssl.create_default_context(cafile=cert)
    except (OSError, ValueError) as exc:
        raise ValueError("ACP completion requires a readable, valid AGENT_CORE_CA_CERT") from exc


class CoffeeBusyError(RuntimeError):
    """Raised when coffee_machine already has an active brew/order."""


_COFFEE_TYPES = {"iced_americano","hot_coffee", "iced_coffee", "hot_syrup_coffee", "iced_syrup_coffee"}
_MILK_TYPES = {
    "tulip_latte", "hot_milk_coffee", "iced_milk_coffee", "hot_syrup_milk_coffee",
    "iced_syrup_milk_coffee", "printable_beverage",
}


def _label_values(groups: Any, name: str) -> set[str]:
    if not isinstance(groups, list):
        return set()
    values = set()
    for group in groups:
        if not isinstance(group, dict) or not isinstance(group.get("items"), list):
            continue
        for option in group["items"]:
            if not isinstance(option, dict):
                continue
            if group.get("name") == name and option.get("value"):
                values.add(str(option["value"]))
            values.update(_label_values(option.get("items"), name))
    return values


def _is_printable(item: dict[str, Any]) -> bool:
    return item.get("name") == "printable_beverage" or bool(
        _label_values(item.get("materialLabels"), "printable_image")
    )


def _material_availability(row: dict[str, Any]) -> str:
    # 10 uses quantity, 20 counts uses, and 30 reports a sensor state.
    if str(row.get("countWay")) == "30":
        signal = row.get("cupStatus")
        if str(signal) == "1":
            return "available"
        if str(signal) == "0":
            return "unavailable"
        return "unknown"
    try:
        remain = float(row["remain"])
        stop = float(row.get("stopThreshold") or 0)
    except (KeyError, TypeError, ValueError):
        return "unknown"
    if not math.isfinite(remain) or not math.isfinite(stop) or stop < 0:
        return "unknown"
    return "available" if remain > 0 and remain > stop else "unavailable"


def _drink_availability(
    item: dict[str, Any], materials: dict[str, str], machine_status: int,
) -> dict[str, Any]:
    unavailable = []
    unknown = []
    if machine_status in (406, 410, 415):
        unavailable.append(f"Machine status: {machine_status}")
    elif machine_status not in (200, 423):
        unknown.append("Machine operating state unknown")

    kind = item.get("name")
    # Recipe and material codes were observed on ArmCafe device 12.
    # Older menu responses can omit the vendor recipe type (`name`); the Chinese
    # display-name fallback keywords ("玫瑰", "榛果", "拿铁", "卡布奇诺", "澳白咖啡", "美式")
    # also come from device-12 menu observations. If a kiosk renames or adds drinks,
    # re-check `name`, `nameCn`, `goodsName`, and `materialLabels` (cup/syrup).
    display_name = str(item.get("nameCn") or item.get("goodsName") or "")
    known_kind = kind in _COFFEE_TYPES or kind in _MILK_TYPES
    needs_syrup = "syrup" in str(kind) or (
        not kind and any(word in display_name for word in ("玫瑰", "榛果"))
    )
    cups = _label_values(item.get("materialLabels"), "cup")
    syrup = _label_values(item.get("materialLabels"), "syrup")
    required = [next(iter(cups)) if len(cups) == 1 else "cup_hot_10oz", "bean_hoppers1"]
    if len(cups) > 1:
        unknown.append("Cup selection ambiguous")
    if kind in _MILK_TYPES or (
        not kind and ("拿铁" in display_name or display_name in ("卡布奇诺", "澳白咖啡"))
    ):
        required.append("milk")
    elif not known_kind and (kind or "美式" not in display_name):
        unknown.append(f"Unsupported recipe type: {str(kind or 'missing')[:80]}")
    if needs_syrup or syrup:
        if syrup in ({"syrup1"}, {"syrup2"}):
            required.extend(syrup)
        else:
            unknown.append("Syrup mapping unknown (check materialLabels.syrup)")
    for code in required:
        status = materials.get(code, "unknown")
        if status == "unavailable":
            unavailable.append(f"{code} unavailable")
        elif status == "unknown":
            unknown.append(f"{code} status unknown")
    return {
        "availability": "unavailable" if unavailable else "unknown" if unknown else "available",
        "availability_reasons": unavailable + unknown,
    }


class CoffeePlugin:
    """Provides the ordering and operations cards for a shared cloud client."""

    PREFIX = "coffee"

    def __init__(
        self,
        config: dict[str, Any],
        *,
        client: CoffeeApiClient | None = None,
        tools_changed: Callable[[], None] | None = None,
        notify: Callable[[str, str, dict[str, Any]], None] | None = None,
        payment_required: bool | None = None,
        grant_verifier: PaymentGrantVerifier | None = None,
    ):
        self.config = config or {}
        cfg = self.config.get("coffee", {})
        self.client = client if client is not None else CoffeeApiClient(self.config)

        if payment_required is not None:
            self._payment_required = bool(payment_required)
        else:
            env_req = os.environ.get("ARMCAFE_PAYMENT_REQUIRED", "").strip().lower()
            # Fail-Closed parsing: ONLY explicit false tokens disable the payment gate;
            # typos or unrecognised values (e.g. "on", "required", "ture") stay fail-closed (True).
            if not env_req:
                self._payment_required = bool(cfg.get("payment_required", True))
            elif env_req in ("0", "false", "no", "off"):
                self._payment_required = False
            elif env_req in ("1", "true", "yes", "on"):
                self._payment_required = True
            else:
                print(
                    f"[armcafe] WARNING: unrecognised ARMCAFE_PAYMENT_REQUIRED={env_req!r}; "
                    "defaulting to True (fail-closed).",
                    flush=True,
                )
                self._payment_required = True
        self._grant_verifier = grant_verifier or PaymentGrantVerifier("qarmbot-armcafe")
        self._hosted_orders: dict[str, dict[str, Any]] = {}
        self._hosted_orders_corrupt: bool = False
        hosted_env = os.environ.get("ARMCAFE_HOSTED_ORDERS_PATH", "").strip()
        if hosted_env:
            self._hosted_orders_path: Path | None = Path(hosted_env)
        else:
            ledger_p = getattr(self._grant_verifier, "_ledger_path", None)
            self._hosted_orders_path = (
                Path(ledger_p).parent / "armcafe_hosted_orders.json" if ledger_p is not None else None
            )
        self._load_hosted_orders()

        self._menu_poll_interval_s = max(0.5, float(cfg.get("menu_poll_interval_s", 1.0) or 1.0))
        self._menu_poll_max_interval_s = max(
            self._menu_poll_interval_s,
            float(cfg.get("menu_poll_max_interval_s", 30.0) or 30.0),
        )
        self._menu_version = 0
        self._order_poll_interval_s = max(1.0, float(cfg.get("order_poll_interval_s", 2.0) or 2.0))
        self._order_timeout_s = max(10.0, float(cfg.get("order_timeout_s", 600.0) or 600.0))
        self._max_cups_per_order = max(1, min(10, int(cfg.get("max_cups_per_order", 10) or 10)))

        self._notify = notify
        self._tools_changed = tools_changed
        self._completion_gate = CompletionGate()
        self._last_state_log_err: str | None = None
        self._last_menu_log_err: str | None = None
        self._last_fulfill_poll_err: str | None = None

        self._lock = threading.RLock()
        self._menu_refresh_lock = threading.RLock()
        self._active_tools: set[str] = set()
        self._menu_stop_event = threading.Event()
        self._menu_wake_event = threading.Event()
        # Separate shutdown event for active cloud-order workers: card-level dispatch('stop')
        # leaves already submitted cloud orders running, while process-level stop() sets this
        # event to cancel workers on driver exit.
        self._order_shutdown_event = threading.Event()
        self._menu_poll_thread: threading.Thread | None = None
        self._order_thread: threading.Thread | None = None

        self._last_busy: dict[str, Any] = {
            "status": 0,
            "status_label": "unknown",
            "busy": False,
            "idle": False,
            "online": False,
            "unknown": True,
            "message": "not polled yet",
        }
        self._last_menu: list[dict[str, Any]] = []
        self._last_full_menu: list[dict[str, Any]] = []
        self._off_sale_refresh_at = 0.0
        self._last_menu_error: str | None = None
        self._last_menu_success: float | None = None
        self._order_in_progress = False
        self._in_flight_commerce_order_id: str | None = None
        self._active_order: dict[str, Any] | None = None
        self._last_order: dict[str, Any] | None = None
        self._price_overrides_by_id: dict[int, float] = {}
        self._price_overrides_by_name: dict[str, float] = {}

        prices_dir = os.environ.get("ARMCAFE_PRICES_DIR", "").strip()
        self._prices_file = Path(prices_dir) / "armcafe.json" if prices_dir else None
        raw_overrides = os.environ.get("ARMCAFE_PRICE_OVERRIDES_JSON", "").strip() or cfg.get("price_overrides_json", "")
        self._prices_unreadable = False
        try:
            if self._prices_file is not None:
                try:
                    raw_overrides = json.loads(self._prices_file.read_text(encoding="utf-8"))
                except FileNotFoundError:
                    pass
                else:
                    if not isinstance(raw_overrides, dict):
                        raise ValueError("Persisted ArmCafe prices must be a JSON object")
            self._apply_price_overrides_json(raw_overrides)
        except (OSError, ValueError) as exc:
            self._prices_unreadable = True
            print(f"[armcafe] Price overrides unavailable ({type(exc).__name__}); ordering disabled", flush=True)

        env_ops_pwd = os.environ.get("ARMCAFE_OPS_PASSWORD")
        raw_ops_pwd = env_ops_pwd if (env_ops_pwd is not None and env_ops_pwd.strip()) else cfg.get("ops_password", "")
        self._ops_password: str = str(raw_ops_pwd or "").strip()

    @staticmethod
    def _format_cloud_error(exc: Exception) -> str:
        if isinstance(exc, CoffeeApiError):
            if exc.code is not None:
                return f"CoffeeApiError(code={exc.code})"
            return "CoffeeApiError"
        return type(exc).__name__

    @staticmethod
    def _is_transient_poll_error(exc: Exception) -> bool:
        if isinstance(exc, CoffeeApiError) and exc.code is not None:
            # 401/403 token refresh is already retried inside CoffeeApiClient._call();
            # treat other 4xx (except 408/429) as permanent so polling fails fast.
            if 400 <= exc.code < 500 and exc.code not in (408, 429):
                return False
        return True

    @classmethod
    def _unknown_busy_state(cls, exc: Exception) -> dict[str, Any]:
        status_code = 409 if isinstance(exc, CoffeeApiError) and exc.code == 409 else 500
        return {
            "status": status_code,
            "status_label": BUSY_STATUS_DESCRIPTIONS.get(status_code, "error"),
            "busy": False,
            "idle": False,
            "online": False,
            "unknown": True,
            "message": cls._format_cloud_error(exc),
        }

    @staticmethod
    def _extract_menu_item_meta(item: dict[str, Any]) -> tuple[int | None, str, Any]:
        raw_mid = item.get("makeConfigId") if item.get("makeConfigId") is not None else item.get("id")
        mid: int | None = None
        if raw_mid is not None:
            try:
                mid = int(raw_mid)
            except (TypeError, ValueError):
                mid = None
        name = str(
            item.get("goodsName")
            or item.get("nameCn")
            or item.get("name")
            or ""
        ).strip()
        return mid, name, item.get("price")

    @classmethod
    def _merge_full_menu(
        cls,
        on_sale_items: list[dict[str, Any]],
        off_sale_items: list[dict[str, Any]],
    ) -> list[dict[str, Any]]:
        """Merge on-sale (state=1) and off-sale (state=0) items, keeping on-sale first."""
        merged: list[dict[str, Any]] = []
        seen_keys: set[tuple[int | None, str]] = set()
        for state_flag, batch in ((1, on_sale_items), (0, off_sale_items)):
            for item in batch:
                if not isinstance(item, dict):
                    continue
                mid, name, _ = cls._extract_menu_item_meta(item)
                dedup_key = (mid, name)
                if dedup_key in seen_keys:
                    continue
                seen_keys.add(dedup_key)
                tagged = dict(item)
                tagged["_menu_state"] = state_flag
                merged.append(tagged)
        return merged

    def _cached_menu_dropdown_options(
        self,
    ) -> tuple[list[dict[str, Any]], ...]:
        """Build menu hint options strictly from in-memory caches (zero network I/O)."""
        with self._lock:
            menu_snapshot = self._menu_with_prices(self._last_menu)
            full_snapshot = self._menu_with_prices(self._last_full_menu or self._last_menu)
        name_options: list[dict[str, Any]] = []
        art_options: list[dict[str, Any]] = []
        seen_art_names: set[str] = set()
        id_options: list[dict[str, Any]] = []
        seen_names: set[str] = set()
        seen_ids: set[int] = set()
        for item in menu_snapshot:
            if not isinstance(item, dict):
                continue
            mid, name, price = self._extract_menu_item_meta(item)
            meta_parts: list[str] = []
            if mid is not None:
                meta_parts.append(f"ID:{mid}")
            if price is not None:
                meta_parts.append(f"¥{price}")
            title = f"{name} ({', '.join(meta_parts)})" if (name and meta_parts) else (name or f"ID:{mid}")
            if item.get("availability") == "available" and name:
                options, seen = (art_options, seen_art_names) if _is_printable(item) else (name_options, seen_names)
                if name not in seen:
                    seen.add(name)
                    options.append({"const": name, "title": title})
            if mid is not None and mid not in seen_ids:
                seen_ids.add(mid)
                id_options.append({"const": mid, "title": title})

        full_name_options: list[dict[str, Any]] = []
        seen_full_keys: set[str] = set()
        on_sale_options: list[dict[str, Any]] = []
        off_sale_options: list[dict[str, Any]] = []
        for item in full_snapshot:
            if not isinstance(item, dict):
                continue
            mid, name, price = self._extract_menu_item_meta(item)
            key = str(mid) if mid is not None else name
            if not name or key in seen_full_keys:
                continue
            seen_full_keys.add(key)
            raw_state = item.get("_menu_state", item.get("state", 1))
            is_off_sale = str(raw_state).strip() == "0"
            meta_parts = []
            if mid is not None:
                meta_parts.append(f"ID:{mid}")
            if price is not None:
                meta_parts.append(f"¥{price}")
            tag = " [已下架]" if is_off_sale else ""
            title = f"{name}{tag} ({', '.join(meta_parts)})" if meta_parts else f"{name}{tag}"
            full_name_options.append({"const": key, "title": title})
            if mid is not None and mid > 0:
                options = off_sale_options if is_off_sale else on_sale_options
                options.append({"const": key, "title": title})
        return name_options, art_options, id_options, full_name_options, on_sale_options, off_sale_options

    def get_tools(self) -> list[dict[str, Any]]:
        (
            name_options, art_options, id_options, full_name_options, on_sale_options, off_sale_options,
        ) = self._cached_menu_dropdown_options()
        return build_coffee_tools(
            max_cups_per_order=self._max_cups_per_order,
            order_timeout_s=self._order_timeout_s,
            name_options=name_options,
            id_options=id_options,
            full_name_options=full_name_options,
            art_options=art_options,
            on_sale_options=on_sale_options,
            off_sale_options=off_sale_options,
        )

    def start(self) -> None:
        # Process-level restart only clears the order shutdown flag; stop() cleared
        # _active_tools, so the menu poller is re-armed lazily when a card calls start_card().
        with self._lock:
            self._order_shutdown_event.clear()

    def stop(self) -> None:
        with self._lock:
            self._active_tools.clear()
            self._order_shutdown_event.set()
            self._menu_stop_event.set()
            self._menu_wake_event.set()
            menu_thread = self._menu_poll_thread
            order_thread = self._order_thread
        if menu_thread is not None and menu_thread is not threading.current_thread():
            menu_thread.join(timeout=2.0)
        if order_thread is not None and order_thread.is_alive() and order_thread is not threading.current_thread():
            order_thread.join(timeout=2.0)

    def response_sent(self, action_id: Any) -> None:
        if isinstance(action_id, AdmittedAction):
            self._completion_gate.release(str(action_id))

    def _emit_completion(
        self,
        action_id: str,
        status: str,
        result: dict[str, Any],
        *,
        source: str = "coffee_maker",
    ) -> bool:
        self._completion_gate.wait(action_id, timeout=10.0)
        if self._notify is not None:
            self._notify(action_id, status, result)
            acked = True
        else:
            # require_ca_cert=True enforces HTTPS + CERT_REQUIRED against AGENT_CORE_CA_CERT
            # with check_hostname=False because Agent Core's self-signed cert has no SAN (README_dev.md).
            acked = bool(
                acp_notify(
                    action_id,
                    status,
                    result,
                    source,
                    retries=2,
                    verify_ack=True,
                    require_ca_cert=True,
                )
            )
        with self._lock:
            if self._last_order is not None and self._last_order.get("action_id") == action_id:
                self._last_order["acp_acknowledged"] = acked
        return acked

    def _log_error_transition(self, attr_name: str, label: str, err: str | None) -> None:
        with self._lock:
            prev = getattr(self, attr_name)
            if prev == err:
                return
            setattr(self, attr_name, err)
        if err is not None:
            print(f"[coffee] {label} failed: {err}", flush=True)
        elif prev is not None:
            print(f"[coffee] {label} recovered", flush=True)

    def acp_status(self) -> dict[str, Any]:
        """Report whether ACP completion callback prerequisites are currently valid."""
        if self._notify is not None:
            return {"acp_ready": True, "acp_error": None}
        try:
            validate_acp_config()
            return {"acp_ready": True, "acp_error": None}
        except ValueError as exc:
            return {"acp_ready": False, "acp_error": str(exc)}

    def _menu_poll_loop(
        self,
        stop_event: threading.Event,
        wake_event: threading.Event | None = None,
    ) -> None:
        interval = self._menu_poll_interval_s
        while True:
            if wake_event is None:
                if stop_event.wait(interval):
                    break
            else:
                woke = wake_event.wait(interval)
                if stop_event.is_set():
                    break
                if woke:
                    wake_event.clear()
                    interval = self._menu_poll_interval_s
            if not self.client.configured:
                interval = min(self._menu_poll_max_interval_s, interval * 2)
                continue
            with self._lock:
                version_before = self._menu_version
            try:
                payload = self._refresh_menu(stop_event=stop_event)
                with self._lock:
                    changed = self._menu_version != version_before
                if payload.get("error"):
                    interval = min(self._menu_poll_max_interval_s, interval * 2)
                elif changed:
                    interval = self._menu_poll_interval_s
                else:
                    interval = min(self._menu_poll_max_interval_s, interval * 2)
            except Exception as exc:
                interval = min(self._menu_poll_max_interval_s, interval * 2)
                if not stop_event.is_set():
                    self._log_error_transition("_last_menu_log_err", "menu poll", self._format_cloud_error(exc))

    def _state_payload(self) -> dict[str, Any]:
        with self._lock:
            return {
                "timestamp": time.time(),
                "configured": self.client.configured,
                "machine": dict(self._last_busy),
                "active_order": dict(self._active_order) if self._active_order else None,
                "last_order": dict(self._last_order) if self._last_order else None,
            }

    def _menu_with_prices(self, items: list[dict[str, Any]]) -> list[dict[str, Any]]:
        with self._lock:
            decorated = []
            for item in items:
                if not isinstance(item, dict):
                    continue
                mid, name, cloud_price = self._extract_menu_item_meta(item)
                override = self._price_override(mid, name)
                row_out = {
                    **item,
                    "price": cloud_price if override is None else override,
                    "cloud_price": cloud_price,
                    "price_overridden": override is not None,
                }
                if "makeConfigId" not in row_out and mid is not None:
                    row_out["makeConfigId"] = mid
                decorated.append(row_out)
            return decorated

    def _menu_changed(self) -> None:
        with self._lock:
            self._menu_version += 1
        if self._tools_changed is not None:
            self._tools_changed()

    def _menu_payload(self) -> dict[str, Any]:
        with self._lock:
            menu = self._menu_with_prices(self._available_menu())
            payload: dict[str, Any] = {
                "timestamp": time.time(),
                "configured": self.client.configured,
                "state_filter": 2,
                "filter": "available",
                "count": len(menu),
                "menu": menu,
            }
            if self._last_menu_error:
                payload["error"] = self._last_menu_error
                payload["stale"] = True
            return payload

    def _refresh_state(self) -> dict[str, Any]:
        if self.client.configured:
            try:
                busy = self.client.is_busy()
                error = None
            except Exception as exc:
                busy = self._unknown_busy_state(exc)
                error = self._format_cloud_error(exc)
            with self._lock:
                self._last_busy = busy
            self._log_error_transition("_last_state_log_err", "state query", error)
        return self._state_payload()

    def _available_menu(self) -> list[dict[str, Any]]:
        return [item for item in self._last_menu if item.get("availability") == "available"]

    def _read_material_availability(self, **target: Any) -> dict[str, str]:
        materials = self.client.query_materials(**target)
        statuses: dict[str, str] = {}
        for row in materials:
            if not isinstance(row, dict) or not row.get("materialCode"):
                continue
            code = str(row["materialCode"])
            status = _material_availability(row)
            statuses[code] = status if code not in statuses or statuses[code] == status else "unknown"
        return statuses

    def _check_menu_availability(self, items: list[dict[str, Any]], *, strict: bool = False, **target: Any) -> list[dict[str, Any]]:
        try:
            machine_status = self.client.is_busy(**target)["status"]
        except (CoffeeApiError, OSError):
            if strict:
                raise
            machine_status = 0
        try:
            materials = self._read_material_availability(**target)
        except (CoffeeApiError, OSError):
            if strict:
                raise
            materials = {}
        return [
            {**item, **_drink_availability(item, materials, machine_status)}
            for item in items if isinstance(item, dict)
        ]

    def _refresh_menu(
        self,
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
        state: int = 1,
        refresh_off_sale_now: bool = False,
        stop_event: threading.Event | None = None,
    ) -> dict[str, Any]:
        with self._menu_refresh_lock:
            return self._refresh_menu_locked(
                corp_uuid=corp_uuid, equipment_id=equipment_id, state=state,
                refresh_off_sale_now=refresh_off_sale_now, stop_event=stop_event,
            )

    def _refresh_menu_locked(
        self,
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
        state: int = 1,
        refresh_off_sale_now: bool = False,
        stop_event: threading.Event | None = None,
    ) -> dict[str, Any]:
        if self.client.configured:
            try:
                state_int = int(state)
                items = self.client.query_menu(
                    corp_uuid=corp_uuid,
                    equipment_id=equipment_id,
                    state=state_int,
                )
                if stop_event is not None and stop_event.is_set():
                    return self._menu_payload()
                off_sale_items: list[dict[str, Any]] | None = None
                if state_int == 1:
                    items = self._check_menu_availability(items, strict=True, corp_uuid=corp_uuid, equipment_id=equipment_id)
                    with self._lock:
                        refresh_off_sale = refresh_off_sale_now or time.monotonic() >= self._off_sale_refresh_at
                        if refresh_off_sale:
                            # Throttle retries too, while retaining the last good list.
                            self._off_sale_refresh_at = time.monotonic() + 60
                    if refresh_off_sale:
                        try:
                            off_sale_items = self.client.query_menu(
                                corp_uuid=corp_uuid,
                                equipment_id=equipment_id,
                                state=0,
                            )
                        except CoffeeApiError:
                            if refresh_off_sale_now:
                                with self._lock:
                                    self._off_sale_refresh_at = 0.0
                                raise
                if stop_event is not None and stop_event.is_set():
                    return self._menu_payload()
                with self._lock:
                    before = self._cached_menu_dropdown_options()
                    if state_int == 1:
                        self._last_menu = list(items)
                        self._last_menu_success = time.monotonic()
                        if off_sale_items is None:
                            off_sale_items = [item for item in self._last_full_menu if item.get("_menu_state") == 0]
                        self._last_full_menu = self._merge_full_menu(list(items), off_sale_items)
                    else:
                        self._last_full_menu = self._merge_full_menu(list(self._last_menu), list(items))
                        self._off_sale_refresh_at = time.monotonic() + 60
                    if state_int == 1:
                        self._last_menu_error = None
                    changed = before != self._cached_menu_dropdown_options()
                if changed:
                    self._menu_changed()
                self._log_error_transition("_last_menu_log_err", "menu poll", None)
            except Exception as exc:
                if stop_event is not None and stop_event.is_set():
                    return self._menu_payload()
                err_label = self._format_cloud_error(exc)
                with self._lock:
                    had_available = bool(self._available_menu())
                    expired = self._last_menu_success is None or time.monotonic() - self._last_menu_success >= 15
                    if expired:
                        self._last_menu = [
                            {**item, "availability": "unknown", "availability_reasons": ["Menu refresh failed"]}
                            for item in self._last_menu
                        ]
                    self._last_menu_error = err_label
                if expired and had_available:
                    self._menu_changed()
                self._log_error_transition("_last_menu_log_err", "menu poll", err_label)
        if stop_event is not None and stop_event.is_set():
            return self._menu_payload()
        return self._menu_payload()

    def set_menu_sale_state(self, menu_id: int, *, on_sale: bool) -> dict[str, Any]:
        with self._menu_refresh_lock:
            self.client.set_menu_sale_state(menu_id, on_sale=on_sale)
            with self._lock:
                self._off_sale_refresh_at = 0.0
            result = self._refresh_menu_locked(refresh_off_sale_now=True)
        return {
            "state": "ok",
            "menu_id": menu_id,
            "sale_state": "ON" if on_sale else "OFF",
            "menu_refreshed": not bool(result.get("error")),
            **({"menu_error": result["error"]} if result.get("error") else {}),
        }

    def _resolve_flower_url(self, source: dict[str, Any], *, default_flower: str = "") -> str:
        flower = str(source.get("flower") or "").strip()
        if flower:
            try:
                url = urlsplit(flower)
                valid = url.scheme in ("http", "https") and bool(url.hostname)
            except ValueError:
                valid = False
            if not valid or any(char.isspace() for char in flower):
                raise ValueError("flower must be an absolute HTTP or HTTPS image URL")
            return flower
        file_path = source.get("print_image_path")
        image_base64 = source.get("print_image_base64")
        if file_path or image_base64:
            return self.client.upload_print_image(
                file_path=str(file_path) if file_path else None,
                image_base64=str(image_base64) if image_base64 else None,
                filename=str(source["print_image_filename"]) if source.get("print_image_filename") else None,
            )
        return default_flower

    @staticmethod
    def _parse_override_price(raw_price: Any) -> float:
        if isinstance(raw_price, bool):
            raise ValueError("price must be a non-negative finite number")
        try:
            val = float(raw_price)
        except (TypeError, ValueError) as exc:
            raise ValueError("price must be a non-negative finite number") from exc
        if not math.isfinite(val) or val < 0:
            raise ValueError("price must be a non-negative finite number")
        rounded = round(val, 2)
        if abs(val - rounded) > 1e-9:
            raise ValueError("price must have at most 2 decimal places (sub-cent values are rejected)")
        return rounded

    def _apply_price_overrides_json(self, raw: Any) -> None:
        """Parse and atomically replace price overrides from config/env JSON."""
        if raw is None:
            return
        if isinstance(raw, dict):
            parsed = raw
        else:
            text = str(raw).strip()
            if not text:
                # Blank string from empty UI form replay preserves existing/env overrides.
                return
            try:
                parsed = json.loads(text)
            except json.JSONDecodeError as exc:
                raise ValueError(f"price_overrides_json must be a valid JSON object: {exc.msg}") from exc
        if not isinstance(parsed, dict):
            raise ValueError("price_overrides_json must be a JSON object mapping drink name or makeConfigId to price")
        new_by_id: dict[int, float] = {}
        new_by_name: dict[str, float] = {}
        for raw_key, raw_val in parsed.items():
            key = str(raw_key).strip()
            if not key:
                raise ValueError("price_overrides_json keys must be non-empty strings")
            price = self._parse_override_price(raw_val)
            if key.isdigit() and int(key) >= 1:
                new_by_id[int(key)] = price
            else:
                new_by_name[key] = price
        with self._lock:
            self._price_overrides_by_id = new_by_id
            self._price_overrides_by_name = new_by_name

    def _price_overrides_snapshot(self) -> dict[str, Any]:
        with self._lock:
            by_id = {str(k): v for k, v in sorted(self._price_overrides_by_id.items())}
            by_name = dict(sorted(self._price_overrides_by_name.items()))
        return {
            "by_id": by_id,
            "by_name": by_name,
            "count": len(by_id) + len(by_name),
        }

    def _price_override(self, make_config_id: int | None, goods_name: str) -> float | None:
        with self._lock:
            return self._price_overrides_by_id.get(make_config_id, self._price_overrides_by_name.get(goods_name.strip()))

    def _resolve_effective_price(self, make_config_id: int, goods_name: str, menu_price: Any) -> float:
        with self._lock:
            if self._prices_unreadable:
                raise ValueError("Price overrides unavailable; restore the price file or clear all overrides")
            override = self._price_override(make_config_id, goods_name)
        if override is not None:
            return override
        if menu_price is None or (isinstance(menu_price, str) and not menu_price.strip()):
            raise ValueError(
                f"menu item {goods_name or make_config_id!r} has no price; "
                "refusing to default to 0.0 (configure via coffee_ops.set_price or ARMCAFE_PRICE_OVERRIDES_JSON, "
                "or verify cloud menu)"
            )
        try:
            return self._parse_override_price(menu_price)
        except ValueError as exc:
            raise ValueError(
                f"menu item {goods_name or make_config_id!r} has invalid price: {exc}"
            ) from exc

    def is_tool_active(self, tool_name: str) -> bool:
        with self._lock:
            return tool_name in self._active_tools

    def set_tool_active(self, tool_name: str, active: bool) -> None:
        with self._lock:
            if active:
                self._active_tools.add(tool_name)
                if self._menu_poll_thread is None or self._menu_stop_event.is_set():
                    stop_event = threading.Event()
                    wake_event = threading.Event()
                    self._menu_stop_event = stop_event
                    self._menu_wake_event = wake_event
                    self._menu_poll_thread = threading.Thread(
                        target=self._menu_poll_loop,
                        args=(stop_event, wake_event),
                        daemon=True,
                        name="armcafe-menu-refresh",
                    )
                    self._menu_poll_thread.start()
            else:
                self._active_tools.discard(tool_name)
                if not self._active_tools:
                    self._menu_stop_event.set()
                    self._menu_wake_event.set()

    def start_card(self, tool_name: str) -> None:
        if not self.client.configured:
            raise ValueError(
                f"{tool_name} requires coffee account and password configured in coffee_ops before starting"
            )
        self.client.login(force=False)
        with self._lock:
            needs_menu = not self._active_tools
        if needs_menu:
            self._refresh_menu()
        self.set_tool_active(tool_name, True)

    def price_overrides_snapshot(self) -> dict[str, Any]:
        return self._price_overrides_snapshot()

    def _save_price_overrides(self, by_id: dict[int, float], by_name: dict[str, float]) -> None:
        """Persist under the caller's lock before replacing the active overrides."""
        path = self._prices_file
        if path is not None:
            temporary = None
            try:
                path.parent.mkdir(parents=True, exist_ok=True)
                with tempfile.NamedTemporaryFile(
                    mode="w", encoding="utf-8", dir=path.parent, prefix=".armcafe-", delete=False,
                ) as f:
                    temporary = Path(f.name)
                    json.dump({**{str(key): price for key, price in by_id.items()}, **by_name}, f, ensure_ascii=False)
                    f.flush()
                    os.fsync(f.fileno())
                temporary.replace(path)
            except OSError as exc:
                raise ValueError("Could not persist ArmCafe price changes") from exc
            finally:
                if temporary is not None:
                    temporary.unlink(missing_ok=True)
        self._price_overrides_by_id = by_id
        self._price_overrides_by_name = by_name
        self._prices_unreadable = False

    def set_price_override(self, goods_name_or_id: Any, raw_price: Any) -> dict[str, Any]:
        key = str(goods_name_or_id or "").strip()
        if not key:
            raise ValueError("goods_name is required")
        price = self._parse_override_price(raw_price)
        with self._lock:
            if self._prices_unreadable:
                raise ValueError("Price overrides unavailable; restore the price file or clear all overrides")
            by_id = self._price_overrides_by_id.copy()
            by_name = self._price_overrides_by_name.copy()
            if key.isdigit() and int(key) >= 1:
                by_id[int(key)] = price
            else:
                by_name[key] = price
            self._save_price_overrides(by_id, by_name)
            result = {"key": key, "price": price, "overrides": self._price_overrides_snapshot(),
                      "persisted": self._prices_file is not None}
        self._menu_changed()
        return result

    def clear_price_override(self, goods_name_or_id: Any = None) -> dict[str, Any]:
        key = str(goods_name_or_id or "").strip()
        with self._lock:
            if self._prices_unreadable and key:
                raise ValueError("Price overrides unavailable; restore the price file or clear all overrides")
            by_id = self._price_overrides_by_id.copy()
            by_name = self._price_overrides_by_name.copy()
            if not key:
                removed = bool(by_id or by_name)
                by_id.clear()
                by_name.clear()
            elif key.isdigit() and int(key) >= 1:
                removed = by_id.pop(int(key), None) is not None
            else:
                removed = by_name.pop(key, None) is not None
            if removed or not key:
                self._save_price_overrides(by_id, by_name)
            result = {"cleared": key or "all", "removed": removed,
                      "overrides": self._price_overrides_snapshot(), "persisted": self._prices_file is not None}
        if removed:
            self._menu_changed()
        return result

    def start_try_make(self, args: dict[str, Any]) -> dict[str, Any]:
        return self._start_try_make(args)

    @property
    def ops_password_configured(self) -> bool:
        with self._lock:
            return bool(self._ops_password)

    @property
    def payment_required(self) -> bool:
        return self._payment_required

    def verify_ops_password(self, provided: Any) -> None:
        with self._lock:
            expected = self._ops_password
        if not expected:
            raise ValueError(
                "未配置运维密码，已拒绝受保护操作。请先在 coffee_ops 设置中配置 ops_password "
                "或通过环境变量 ARMCAFE_OPS_PASSWORD 注入后再重试。"
                "(ops_password is not configured; refusing protected operation. "
                "Configure ops_password in coffee_ops or ARMCAFE_OPS_PASSWORD.)"
            )
        candidate = str(provided or "").strip()
        if not candidate:
            raise ValueError(
                "此操作需要密码。请向操作者索取密码后，在 ops_password 参数中传入。"
                "(This operation requires a password. Please ask the operator for the password "
                "and provide it via the 'ops_password' parameter.)"
            )
        if not hmac.compare_digest(candidate.encode("utf-8"), expected.encode("utf-8")):
            raise ValueError("密码错误 (Incorrect password)")

    @contextlib.contextmanager
    def acquire_hardware_op(
        self,
        caller: str,
        *,
        equipment_id: int | None,
        allowed_statuses: Collection[int] = (200,),
    ) -> Iterator[int]:
        """Reserve local access and check the cloud state before issuing a device command."""
        with self._lock:
            if self._order_in_progress or self._active_order is not None:
                raise CoffeeBusyError(f"{caller} blocked while a coffee brew/order or hardware op is in progress")
            self._order_in_progress = True
            self._in_flight_commerce_order_id = None
        try:
            target_id = self.client.resolve_equipment_id(equipment_id)
            try:
                status = self.client.is_busy(equipment_id=target_id)["status"]
            except (CoffeeApiError, OSError) as exc:
                raise CoffeeBusyError(
                    f"{caller} blocked: could not verify machine state ({self._format_cloud_error(exc)})"
                ) from None
            if status not in allowed_statuses:
                label = BUSY_STATUS_DESCRIPTIONS.get(status, "unknown")
                raise CoffeeBusyError(f"{caller} blocked by machine state {status} ({label})")
            yield target_id
        finally:
            with self._lock:
                if self._active_order is None:
                    self._order_in_progress = False

    def _resolve_order_items(
        self,
        args: dict[str, Any],
        *,
        machine_status: int,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
        allow_missing_price: bool = False,
        locked_prices_fen: dict[str, int] | None = None,
    ) -> tuple[list[dict[str, Any]], int]:
        action = args.get("action", "make")
        raw_items = args.get("items")
        if action == "make_latte_art" and raw_items is not None:
            raise ValueError("Use make_latte_art for a single printable drink selection")
        if raw_items is None:
            if action == "make_latte_art":
                goods_name = str(args.get("art_goods_name") or "").strip()
                if not goods_name:
                    raise ValueError("Select a printable drink (art_goods_name)")
                make_config_id = None
            else:
                goods_name = args.get("goods_name")
                make_config_id = args.get("make_config_id")
            if not goods_name and make_config_id is None:
                raise ValueError("either items or goods_name/make_config_id is required")
            single: dict[str, Any] = {"count": int(args.get("count", 1) or 1)}
            if goods_name:
                single["goodsName"] = str(goods_name)
            if make_config_id is not None:
                single["makeConfigId"] = int(make_config_id)
            raw_items = [single]

        if not isinstance(raw_items, list) or not raw_items:
            raise ValueError("items must be a non-empty list")

        def _entry_cup_count(entry: dict[str, Any]) -> int:
            raw_cnt = entry.get("count")
            if raw_cnt is None:
                raw_cnt = entry.get("qty")
            if raw_cnt is None:
                return 1
            return int(raw_cnt)

        total_cups = 0
        for entry in raw_items:
            if not isinstance(entry, dict):
                raise ValueError("each entry in items must be an object")
            cnt = _entry_cup_count(entry)
            if cnt < 1 or cnt > self._max_cups_per_order:
                raise ValueError(f"cup count must be within [1, {self._max_cups_per_order}]")
            total_cups += cnt
        if total_cups < 1 or total_cups > self._max_cups_per_order:
            raise ValueError(f"total cups per order must be within [1, {self._max_cups_per_order}]")

        menu = self.client.query_menu(corp_uuid=corp_uuid, equipment_id=equipment_id, state=1)
        materials = self._read_material_availability(corp_uuid=corp_uuid, equipment_id=equipment_id)

        by_id: dict[int, dict[str, Any]] = {}
        by_uuid: dict[str, dict[str, Any]] = {}
        by_name: dict[str, dict[str, Any]] = {}
        for m in menu:
            if not isinstance(m, dict):
                continue
            raw_mid = m.get("makeConfigId") if m.get("makeConfigId") is not None else m.get("id")
            if raw_mid is not None:
                by_id[int(raw_mid)] = m
            if m.get("mcUUID"):
                by_uuid[str(m["mcUUID"])] = m
            for name_key in ("goodsName", "nameCn", "name"):
                name_val = m.get(name_key)
                if name_val:
                    by_name.setdefault(str(name_val).strip(), m)

        resolved: list[dict[str, Any]] = []
        printable_items: list[bool] = []
        for idx, entry in enumerate(raw_items):
            cnt = _entry_cup_count(entry)
            mid = entry.get("makeConfigId")
            if mid is None:
                mid = entry.get("make_config_id")
            if mid is None:
                mid = entry.get("sku_id")
            if mid is None:
                mid = entry.get("id")
            muuid = entry.get("mcUUID") or entry.get("mc_uuid")
            gname = (
                entry.get("goodsName")
                or entry.get("goods_name")
                or entry.get("nameCn")
                or entry.get("name")
            )

            matched = None
            if mid is not None and int(mid) in by_id:
                matched = by_id[int(mid)]
            elif muuid and str(muuid) in by_uuid:
                matched = by_uuid[str(muuid)]
            elif gname and str(gname).strip() in by_name:
                matched = by_name[str(gname).strip()]

            if matched is None:
                raise ValueError(f"menu item not found for {entry}")

            printable = _is_printable(matched)
            # Single-cup actions enforce printable vs non-printable; `make_batch` intentionally
            # allows mixed regular + printable (latte-art) drinks for the quote-then-dispatch path.
            if action == "make" and printable:
                raise ValueError("Use make_latte_art for printable drinks")
            if action == "make_latte_art" and not printable:
                raise ValueError("make_latte_art requires a printable drink")
            printable_items.append(printable)

            availability = _drink_availability(matched, materials, machine_status)
            if availability["availability"] != "available":
                _, name, _ = self._extract_menu_item_meta(matched)
                reasons = ", ".join(availability["availability_reasons"])
                raise ValueError(f"{name}: {reasons}")

            matched_id = matched.get("makeConfigId") if matched.get("makeConfigId") is not None else matched.get("id")
            if matched_id is None:
                raise ValueError(f"menu item missing makeConfigId/id for {entry}")
            matched_name = (
                matched.get("goodsName")
                or matched.get("nameCn")
                or matched.get("name")
                or gname
                or ""
            )
            # Ignore any caller-supplied price on coffee_maker.make; pricing is controlled
            # strictly by Agent Core's locked grant (when paid), coffee_ops overrides, or live menu.
            entry_item_key = str(entry.get("item_key") or "").strip()
            fallback_key = entry_item_key or f"item_{idx}"
            if locked_prices_fen is not None:
                if fallback_key not in locked_prices_fen:
                    raise ValueError(
                        f"Paid order item {fallback_key!r} missing from Agent Core locked_prices_fen"
                    )
                price = round(int(locked_prices_fen[fallback_key]) / 100.0, 2)
            elif allow_missing_price:
                # Quote/catalog may include items unpriced on vendor cloud (ref_price_fen=None/0);
                # Agent Core reprices strictly from its authoritative pricebook and fails closed on
                # unpriced_sku, so allow_missing_price intentionally avoids failing quote here.
                try:
                    price = self._resolve_effective_price(
                        int(matched_id),
                        str(matched_name),
                        matched.get("price"),
                    )
                except ValueError:
                    price = 0.0
            else:
                price = self._resolve_effective_price(
                    int(matched_id),
                    str(matched_name),
                    matched.get("price"),
                )
            resolved_item: dict[str, Any] = {
                "makeConfigId": int(matched_id),
                "mcUUID": str(matched.get("mcUUID", "")),
                "goodsName": str(matched_name),
                "count": cnt,
                "price": price,
                "sum": round(price * cnt, 2),
            }
            if entry_item_key:
                resolved_item["_item_key"] = entry_item_key
            resolved.append(resolved_item)
        if any(printable_items):
            default_flower: str | None = None
            for item, entry, printable in zip(resolved, raw_items, printable_items):
                if not printable:
                    continue
                flower_url = self._resolve_flower_url(entry)
                if not flower_url:
                    if default_flower is None:
                        default_flower = self._resolve_flower_url(args)
                    flower_url = default_flower
                if not flower_url:
                    raise ValueError("A custom image is required for printable drinks")
                item["flower"] = flower_url
        return resolved, total_cups

    def _machine_ref(self, equipment_id: int | None = None) -> str:
        eq = equipment_id
        if eq is None:
            try:
                eq = self.client.resolve_equipment_id(None)
            except Exception:
                eq = 0
        return f"armcafe:eq:{eq}"

    def _catalog(self, args: dict[str, Any]) -> dict[str, Any]:
        """motus.payable/1 `catalog`: report all on-sale and off-sale SKUs for Agent Core pricebook sync."""
        corp_uuid = args.get("corp_uuid")
        eq_id = parse_equipment_id(args.get("equipment_id"))
        target = {"corp_uuid": corp_uuid, "equipment_id": eq_id}
        on_sale = self._check_menu_availability(self.client.query_menu(**target, state=1), **target)
        try:
            off_sale = self.client.query_menu(**target, state=0)
        except Exception:
            off_sale = []

        merged = self._merge_full_menu(on_sale, off_sale)
        catalog_items: list[dict[str, Any]] = []
        for item in merged:
            mid, name, cloud_price = self._extract_menu_item_meta(item)
            if mid is None or not name:
                continue
            ref_fen: int | None = None
            if cloud_price is not None and str(cloud_price).strip() != "":
                try:
                    parsed = self._parse_override_price(cloud_price)
                    if parsed > 0:
                        ref_fen = int(round(parsed * 100))
                except ValueError:
                    ref_fen = None
            is_on_sale = str(item.get("_menu_state", 1)).strip() != "0"
            available = is_on_sale and item.get("availability") == "available"
            catalog_items.append({
                "sku_id": str(mid),
                "name": name,
                "available": available,
                "availability": item.get("availability", "unavailable" if not is_on_sale else "unknown"),
                "availability_reasons": list(item.get("availability_reasons") or []),
                "ref_price_fen": ref_fen,
                "printable": _is_printable(item),
                "thumbnail_url": str(item.get("goodsImg") or item.get("imgUrl") or ""),
            })
        return {
            "ok": True,
            "currency": "CNY",
            "machine_ref": self._machine_ref(eq_id),
            "items": catalog_items,
        }

    def _quote_order(self, args: dict[str, Any]) -> dict[str, Any]:
        """motus.payable/1 `quote`: validate availability and freeze canonical_request (never creates a cloud brew order).

        Note: for printable latte-art requests carrying raw image bytes/paths, this resolves
        and uploads the print image so the resulting HTTPS flower URL is frozen inside
        `canonical_request` before quote_hash signing. Machine status `423` (currently brewing
        a previous cup) is accepted here so subsequent customers can pay and join Core's FIFO queue.
        """
        target_action = str(args.get("target_action") or "make").strip().lower()
        if target_action not in ("make", "make_latte_art", "make_batch"):
            raise ValueError(f"unsupported payable target_action: {target_action!r}")
        raw_params = args.get("params")
        if not isinstance(raw_params, dict):
            raise ValueError("quote requires params object")

        corp_uuid = raw_params.get("corp_uuid") or args.get("corp_uuid")
        raw_eq_id = parse_equipment_id(raw_params.get("equipment_id") or args.get("equipment_id"))
        eq_id = self.client.resolve_equipment_id(raw_eq_id)

        busy_info = self.client.is_busy(corp_uuid=corp_uuid, equipment_id=eq_id)
        with self._lock:
            self._last_busy = busy_info
        # Allow both 200 (idle) and 423 (currently making previous cup) at quote time so
        # subsequent customers can pay and join the Core FIFO queue without blocking.
        if busy_info["status"] not in (200, 423):
            raise CoffeeApiError(
                f"coffee machine not ready: status={busy_info['status']} ({busy_info['status_label']})",
                code=busy_info["status"],
                payload=busy_info,
            )

        resolved_items, total_cups = self._resolve_order_items(
            {**raw_params, "action": target_action},
            machine_status=busy_info["status"],
            corp_uuid=corp_uuid,
            equipment_id=eq_id,
            allow_missing_price=True,
        )

        # Expand into 1-cup item lines so each cup maps 1-to-1 with an otdUUID for exact partial refunds.
        quoted_items: list[dict[str, Any]] = []
        canonical_items: list[dict[str, Any]] = []
        cup_idx = 0
        for item in resolved_items:
            cnt = int(item.get("count", 1) or 1)
            ref_fen = int(round(float(item.get("price", 0.0)) * 100)) if float(item.get("price", 0.0)) > 0 else None
            for _ in range(cnt):
                item_key = f"item_{cup_idx}"
                cup_idx += 1
                quoted_items.append({
                    "item_key": item_key,
                    "sku_id": str(item["makeConfigId"]),
                    "name": str(item["goodsName"]),
                    "qty": 1,
                    "ref_price_fen": ref_fen,
                    "spec": {
                        "makeConfigId": int(item["makeConfigId"]),
                        "mcUUID": str(item.get("mcUUID", "")),
                        **({"flower": item["flower"]} if item.get("flower") else {}),
                    },
                })
                c_item: dict[str, Any] = {
                    "item_key": item_key,
                    "makeConfigId": int(item["makeConfigId"]),
                    "mcUUID": str(item.get("mcUUID", "")),
                    "goodsName": str(item["goodsName"]),
                    "count": 1,
                }
                if item.get("flower"):
                    c_item["flower"] = item["flower"]
                canonical_items.append(c_item)

        canonical_request: dict[str, Any] = {
            "action": "make_batch",
            "items": canonical_items,
            # Bind the concrete physical equipment_id (and corp_uuid if set) into canonical_request
            # so quote_hash cryptographically anchors the exact machine that will brew the order.
            "equipment_id": int(eq_id),
        }
        if corp_uuid:
            canonical_request["corp_uuid"] = str(corp_uuid)
        if raw_params.get("order_timeout_s") is not None:
            canonical_request["order_timeout_s"] = raw_params["order_timeout_s"]

        return {
            "ok": True,
            "machine_ref": self._machine_ref(eq_id),
            "currency": "CNY",
            "expires_in_s": 180,
            "total_cups": total_cups,
            "items": quoted_items,
            "canonical_request": canonical_request,
        }

    @staticmethod
    def _build_item_outcomes(
        item_keys: list[str],
        otd_uuids: list[str],
        otd_states: dict[str, str],
        error_msg: str = "",
    ) -> list[dict[str, Any]]:
        outcomes: list[dict[str, Any]] = []
        for idx, uid in enumerate(otd_uuids):
            ik = item_keys[idx] if idx < len(item_keys) else f"item_{idx}"
            st = str(otd_states.get(uid) or "WAIT_MAKE").upper()
            if st == "SUCCESS":
                outcomes.append({"item_key": ik, "vendor_ref": uid, "status": "succeeded", "state": st})
            elif st in TERMINAL_FAILURE_STATES:
                outcomes.append({
                    "item_key": ik,
                    "vendor_ref": uid,
                    "status": "failed",
                    "state": st,
                    "reason": f"cup {uid} entered terminal state {st}",
                })
            else:
                outcomes.append({
                    "item_key": ik,
                    "vendor_ref": uid,
                    "status": "pending",
                    "state": st,
                    **({"reason": error_msg} if error_msg else {}),
                })
        return outcomes

    @staticmethod
    def _classify_outcomes_status(outcomes: list[dict[str, Any]]) -> str:
        if not outcomes:
            return "running"
        statuses = [o.get("status") for o in outcomes]
        if any(s not in ("succeeded", "failed") for s in statuses):
            return "running"
        if all(s == "succeeded" for s in statuses):
            return "completed"
        if all(s == "failed" for s in statuses):
            return "failed"
        return "partial_failed"

    def _fulfill_status(self, args: dict[str, Any]) -> dict[str, Any]:
        """motus.payable/1 `fulfill_status`: read-only authoritative fulfillment check for reconciliation & refund verification."""
        order_id = str(args.get("order_id") or "").strip()
        if not order_id:
            raise ValueError("order_id is required for fulfill_status")

        with self._lock:
            candidates = [self._active_order, self._last_order]
            mem_rec = next(
                (dict(c) for c in candidates if isinstance(c, dict) and c.get("commerce_order_id") == order_id),
                None,
            )
            in_flight_same_order = (
                self._order_in_progress and self._in_flight_commerce_order_id == order_id
            )
        disk_rec = self._grant_verifier.get_order_record(order_id)
        hosted_rec = self._get_hosted_order(order_id)
        rec = mem_rec or disk_rec
        if rec is None:
            if in_flight_same_order:
                return {"ok": True, "order_id": order_id, "status": "running", "item_outcomes": []}
            # Safety invariant: NEVER return `not_found` for a known hosted order or when the
            # local hosted-order ledger is corrupted, because hosted orders auto-brew on payment
            # and returning `not_found` could trigger a blind auto-refund.
            if self._hosted_orders_corrupt:
                return {"ok": True, "order_id": order_id, "status": "ambiguous", "item_outcomes": []}
            if hosted_rec is not None:
                rec = {
                    "order_code": hosted_rec.get("order_code"),
                    "order_uuid": hosted_rec.get("vendor_order_id"),
                    "otd_uuids": list(hosted_rec.get("otd_uuids") or []),
                    "otd_states": {},
                    "item_keys": list(hosted_rec.get("item_keys") or []),
                    "corp_uuid": hosted_rec.get("corp_uuid"),
                    "equipment_id": hosted_rec.get("equipment_id"),
                    "status": "ambiguous",
                }
            else:
                return {"ok": True, "order_id": order_id, "status": "not_found", "item_outcomes": []}

        otd_uuids = list(rec.get("otd_uuids") or [])
        otd_states = dict(rec.get("otd_states") or {})
        item_keys = list(rec.get("item_keys") or [])
        # If grant ledger only recorded 'reserved' before a crash, backfill cloud IDs from
        # hosted_rec when available so fulfill_status polls real cups instead of reporting not_found.
        if not otd_uuids and hosted_rec is not None:
            otd_uuids = [str(u) for u in (hosted_rec.get("otd_uuids") or []) if u]
            if not item_keys:
                item_keys = [str(k) for k in (hosted_rec.get("item_keys") or [])]
            if not rec.get("order_code") and hosted_rec.get("order_code"):
                rec = {**rec, "order_code": hosted_rec.get("order_code")}
            if not rec.get("order_uuid") and hosted_rec.get("vendor_order_id"):
                rec = {**rec, "order_uuid": hosted_rec.get("vendor_order_id")}
        rec_corp_uuid = rec.get("corp_uuid") or (hosted_rec or {}).get("corp_uuid")
        rec_equipment_id = rec.get("equipment_id")
        if rec_equipment_id is None and hosted_rec is not None:
            rec_equipment_id = hosted_rec.get("equipment_id")

        # Refresh any non-terminal cup status read-only against cloud if available.
        if otd_uuids and self.client.configured:
            refreshed = False
            for uid in otd_uuids:
                cur_st = str(otd_states.get(uid) or "WAIT_MAKE").upper()
                if cur_st == "SUCCESS" or cur_st in TERMINAL_FAILURE_STATES:
                    continue
                try:
                    res = self.client.query_otd_status(
                        uid,
                        corp_uuid=rec_corp_uuid,
                        equipment_id=rec_equipment_id,
                    )
                    otd_states[uid] = str(res.get("makeState") or res.get("state") or cur_st).upper()
                    refreshed = True
                    self._last_fulfill_poll_err = None
                except Exception as exc:
                    err_sig = f"{order_id}:{uid}:{type(exc).__name__}:{exc}"
                    if err_sig != self._last_fulfill_poll_err:
                        self._last_fulfill_poll_err = err_sig
                        print(
                            f"[armcafe] fulfill_status query_otd_status failed for order={order_id} "
                            f"otd={uid}: {type(exc).__name__}: {exc}",
                            flush=True,
                        )
            if refreshed and disk_rec is not None:
                outcomes = self._build_item_outcomes(item_keys, otd_uuids, otd_states)
                cls_status = self._classify_outcomes_status(outcomes)
                try:
                    self._grant_verifier.update_order_record(
                        order_id, otd_states=otd_states, item_outcomes=outcomes, status=cls_status,
                    )
                except (PaymentGrantError, OSError) as exc:
                    print(
                        f"[armcafe] CRITICAL: fulfill_status failed to persist refreshed ledger state for "
                        f"order={order_id}: {type(exc).__name__}: {exc}",
                        flush=True,
                    )

        outcomes = self._build_item_outcomes(item_keys, otd_uuids, otd_states) if otd_uuids else list(rec.get("item_outcomes") or [])
        has_cloud_order = bool(otd_uuids or rec.get("order_code") or rec.get("order_uuid"))
        if otd_uuids:
            status = self._classify_outcomes_status(outcomes)
        else:
            raw_status = str(rec.get("status") or "").lower()
            if in_flight_same_order:
                status = "running"
            elif mem_rec is None and (hosted_rec is not None or self._hosted_orders_corrupt):
                # Hosted order without pollable otd_uuids (or corrupt hosted ledger) and no live
                # worker thread: report 'ambiguous' so Core escalates to MANUAL_REVIEW immediately
                # instead of returning 'not_found' (blind-refund risk) or hanging as 'running'.
                status = "ambiguous"
            elif not has_cloud_order and mem_rec is None:
                # Load-bearing invariant: `in_flight_same_order` is checked first so an active
                # _start_make call (during is_busy / query_menu before create_order) reports
                # 'running', never 'not_found' (which would trigger a blind auto-refund).
                if raw_status == "reserved":
                    status = "not_found"
                elif raw_status in ("dispatching", "ambiguous"):
                    status = "ambiguous"
                else:
                    status = raw_status or "not_found"
            else:
                status = "running" if raw_status in ("reserved", "dispatching") else (raw_status or "running")
        return {
            "ok": True,
            "order_id": order_id,
            "status": status,
            "action_id": rec.get("action_id") or "",
            "order_code": rec.get("order_code"),
            "order_uuid": rec.get("order_uuid"),
            "item_outcomes": outcomes,
        }

    def _verify_payment_grant_for_make(
        self, args: dict[str, Any]
    ) -> tuple[dict[str, Any] | None, dict[str, int] | None, dict[str, Any] | None]:
        """Verify `_payment_grant` when payment is required or grant is supplied.

        Returns `(grant_info, locked_prices_fen, duplicate_record)`.
        """
        payment_grant = args.get("_payment_grant")
        if not payment_grant:
            if self._payment_required:
                raise PaymentGrantError(
                    "Payment required: coffee_maker execution refused without a valid _payment_grant from payment_cashier",
                    code="missing_grant",
                )
            return None, None, None

        if not isinstance(payment_grant, dict):
            raise PaymentGrantError("_payment_grant must be an object", code="invalid_format")

        priced_items = args.get("_priced_items")
        if not isinstance(priced_items, list) or not priced_items:
            raise PaymentGrantError("Paid execution requires _priced_items matching quote_hash", code="invalid_format")

        total_fen = int(args.get("_total_fen") or 0)
        currency = str(args.get("_currency") or payment_grant.get("currency") or "CNY")
        machine_ref = str(args.get("_machine_ref") or self._machine_ref(parse_equipment_id(args.get("equipment_id"))))
        canonical_req = {k: v for k, v in args.items() if not str(k).startswith("_")}

        if total_fen <= 0 or total_fen != int(payment_grant.get("paid_fen") or 0):
            raise PaymentGrantError(
                f"Paid total_fen ({total_fen}) does not match grant paid_fen ({payment_grant.get('paid_fen')})",
                code="quote_hash_mismatch",
            )
        # Validate per-item structure without rejecting total_fen != sum(subtotal_fen):
        # Core's Ed25519 signature over compute_quote_hash(..., items_priced, total_fen)
        # cryptographically authenticates full-price, discounted external-OMS, and
        # follow_vendor_within_bounds (where vendor price may be below OR above Core's catalog).
        for it in priced_items:
            if not isinstance(it, dict):
                raise PaymentGrantError("_priced_items entries must be objects", code="invalid_format")
            qty = int(it.get("qty") or 0)
            unit_fen = int(it.get("unit_price_fen") or 0)
            sub_fen = int(it.get("subtotal_fen", unit_fen * qty))
            if qty <= 0 or unit_fen < 0 or sub_fen != unit_fen * qty:
                raise PaymentGrantError(
                    f"Invalid _priced_items entry for {it.get('item_key')!r}",
                    code="invalid_format",
                )

        expected_hash = compute_quote_hash(
            currency=currency,
            machine_ref=machine_ref,
            items_priced=priced_items,
            total_fen=total_fen,
            canonical_request=canonical_req,
        )
        is_duplicate, record = self._grant_verifier.verify_and_reserve(
            payment_grant,
            tool_name="coffee_maker",
            expected_quote_hash=expected_hash,
        )
        if is_duplicate:
            return payment_grant, None, record

        locked_prices = {str(it["item_key"]): int(it["unit_price_fen"]) for it in priced_items}
        return payment_grant, locked_prices, None

    def _safe_release_unused_reservation(self, order_id: str | None, grant_jti: str | None) -> None:
        """Best-effort release of an unused grant reservation; never wedge _order_in_progress on ledger I/O error."""
        if not (order_id and grant_jti):
            return
        try:
            self._grant_verifier.release_unused_reservation(order_id, grant_jti)
        except (PaymentGrantError, OSError) as exc:
            print(
                f"[armcafe] CRITICAL: failed to release unused grant reservation for "
                f"order={order_id}: {type(exc).__name__}: {exc}",
                flush=True,
            )

    def _load_hosted_orders(self) -> None:
        if self._hosted_orders_path is None or not self._hosted_orders_path.exists():
            return
        try:
            raw = json.loads(self._hosted_orders_path.read_text(encoding="utf-8") or "{}")
            if not isinstance(raw, dict):
                raise ValueError(f"hosted orders root must be an object, got {type(raw).__name__}")
            self._hosted_orders = {
                str(k): dict(v) for k, v in raw.items() if isinstance(v, dict)
            }
            self._hosted_orders_corrupt = False
        except Exception as exc:
            # Fail-Closed: mark corrupt so we NEVER overwrite the file or classify missing hosted
            # orders as `PRE_DISPATCH_REJECTED` / `not_found` (which could blind-refund brewing cups).
            self._hosted_orders_corrupt = True
            print(
                f"[armcafe] CRITICAL: failed to load hosted orders ledger ({self._hosted_orders_path}): {exc}",
                flush=True,
            )

    def _save_hosted_order(self, order_id: str, record: dict[str, Any]) -> None:
        if self._hosted_orders_corrupt:
            raise OSError("Hosted orders ledger is corrupted; refusing to overwrite")
        with self._lock:
            # Refresh MRU position on update so long-lived active hosted orders are not evicted early.
            self._hosted_orders.pop(order_id, None)
            self._hosted_orders[order_id] = dict(record)
            while len(self._hosted_orders) > 500:
                oldest = next(iter(self._hosted_orders))
                self._hosted_orders.pop(oldest, None)
            snapshot = dict(self._hosted_orders)
        if self._hosted_orders_path is None:
            return
        self._hosted_orders_path.parent.mkdir(parents=True, exist_ok=True)
        tmp_path: Path | None = None
        try:
            fd, tmp_name = tempfile.mkstemp(
                prefix=".hosted_orders_", suffix=".tmp", dir=str(self._hosted_orders_path.parent),
            )
            tmp_path = Path(tmp_name)
            try:
                os.fchmod(fd, 0o600)
            except OSError:
                pass
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                json.dump(snapshot, fh, ensure_ascii=False)
                fh.flush()
                os.fsync(fh.fileno())
            tmp_path.replace(self._hosted_orders_path)
            tmp_path = None
            # Best-effort POSIX parent-directory fsync matching common/payment_grant._save_ledger_locked.
            try:
                dir_fd = os.open(str(self._hosted_orders_path.parent), os.O_RDONLY)
                try:
                    os.fsync(dir_fd)
                finally:
                    os.close(dir_fd)
            except OSError:
                pass
        finally:
            if tmp_path is not None:
                tmp_path.unlink(missing_ok=True)

    def _get_hosted_order(self, order_id: str | None) -> dict[str, Any] | None:
        if not order_id:
            return None
        with self._lock:
            rec = self._hosted_orders.get(str(order_id))
            return dict(rec) if rec is not None else None

    def _hosted_create_order(self, args: dict[str, Any]) -> dict[str, Any]:
        """motus.payable/1 `hosted_create_order`: create vendor cloud order once & return WeChat QR."""
        order_id = str(args.get("order_id") or "").strip()
        canonical_req = args.get("canonical_request")
        priced_items = args.get("priced_items") or []
        if not order_id or not isinstance(canonical_req, dict):
            return {"error": "order_id and canonical_request object are required", "error_code": "invalid_request"}

        corp_uuid = canonical_req.get("corp_uuid") or args.get("corp_uuid")
        equipment_id = parse_equipment_id(canonical_req.get("equipment_id") or args.get("equipment_id"))
        lang = canonical_req.get("lang") or args.get("lang")

        # Validate hardware online/material status (allow 423 busy so customer #2 can pay and queue).
        busy_info = self.client.is_busy(corp_uuid=corp_uuid, equipment_id=equipment_id)
        with self._lock:
            self._last_busy = busy_info
        if busy_info["status"] not in (200, 423):
            return {
                "error": f"coffee machine not ready: status={busy_info['status']} ({busy_info['status_label']})",
                "error_code": "PRE_DISPATCH_UNAVAILABLE",
            }

        locked_prices_fen: dict[str, int] = {}
        expected_sum_fen = 0
        if isinstance(priced_items, list):
            for it in priced_items:
                if isinstance(it, dict) and it.get("item_key") and it.get("unit_price_fen") is not None:
                    up = int(it["unit_price_fen"])
                    qty = int(it.get("qty", 1) or 1)
                    locked_prices_fen[str(it["item_key"])] = up
                    expected_sum_fen += up * qty

        # Fail-Closed: vendor hosted checkout prices each cup at unit_price_fen; require priced_items
        # whenever total_fen > 0 and refuse discounted total_fen != sum(unit_price_fen * qty)
        # rather than falling back to unverified vendor cloud prices.
        req_total_fen = int(args["total_fen"]) if args.get("total_fen") is not None else None
        if req_total_fen is not None and req_total_fen > 0 and expected_sum_fen <= 0:
            return {
                "error": "Hosted checkout requires non-empty priced_items matching total_fen",
                "error_code": "PRE_DISPATCH_REJECTED",
            }
        if req_total_fen is not None and expected_sum_fen > 0 and req_total_fen != expected_sum_fen:
            return {
                "error": (
                    f"Hosted checkout total_fen ({req_total_fen}) does not match "
                    f"sum of item subtotals ({expected_sum_fen}); discounted hosted checkout is unsupported"
                ),
                "error_code": "PRE_DISPATCH_REJECTED",
            }

        resolved_items, total_cups = self._resolve_order_items(
            canonical_req,
            machine_status=busy_info["status"],
            corp_uuid=corp_uuid,
            equipment_id=equipment_id,
            locked_prices_fen=locked_prices_fen or None,
        )
        item_keys: list[str] = []
        cloud_items: list[dict[str, Any]] = []
        for idx, it in enumerate(resolved_items):
            ik = str(it.get("_item_key") or f"item_{idx}")
            cnt = int(it.get("count", 1) or 1)
            for _ in range(cnt):
                item_keys.append(ik)
            cloud_items.append({k: v for k, v in it.items() if not str(k).startswith("_")})

        coffee_cfg = self.config.get("coffee", {}) if isinstance(self.config, dict) else {}
        cfg_device_sn = str(coffee_cfg.get("device_sn") or "").strip() or None
        order = self.client.create_order(
            cloud_items,
            corp_uuid=corp_uuid,
            equipment_id=equipment_id,
            lang=lang,
            app_code=str(coffee_cfg.get("app_code") or PORTAL_APP_CODE),
            device_sn=cfg_device_sn,
            device_type=str(coffee_cfg.get("device_type") or "browser"),
            table_id=str(coffee_cfg.get("table_id") or "self-pickup"),
        )
        vendor_order_id = str(order.get("orderUUID") or "").strip()
        qr_code_url = str(order.get("qrCodeUrl") or "").strip()
        is_free = bool(order.get("isFree", False))
        # Per QarmBot spec §3.4 & §5: countdown defaults to 300s, WeChat QR expires naturally at 330s.
        duration = int(order.get("duration") or 300)
        trade_type = str(order.get("tradeType") or "").strip()
        device_sn = str(order.get("deviceSn") or cfg_device_sn or "").strip() or None
        # Per QarmBot spec §3.4: qrCodeUrl returns a direct PNG image URL (e.g. .../qrcode.png) —
        # NEVER re-encode an image URL into a QR code!
        parsed_qr = urlsplit(qr_code_url)
        qr_render_mode = (
            "image_url"
            if parsed_qr.scheme.lower() == "https"
            and (parsed_qr.path or "").lower().endswith((".png", ".jpg", ".jpeg", ".webp", ".svg"))
            else "encode_qr"
        )
        vendor_total_fen: int | None = yuan_to_fen(order.get("totalPrice"))

        otd_uuids = [
            str(it["otdUUID"])
            for it in (order.get("items") or [])
            if isinstance(it, dict) and it.get("otdUUID")
        ]
        # Map each commerce item_key to its otdUUID (comma-joined if count > 1).
        refs_by_key: dict[str, list[str]] = {}
        for idx, otd in enumerate(otd_uuids):
            ik = item_keys[idx] if idx < len(item_keys) else f"item_{idx}"
            refs_by_key.setdefault(ik, []).append(otd)
        vendor_item_refs = {ik: ",".join(vals) for ik, vals in refs_by_key.items()}

        if vendor_order_id:
            self._save_hosted_order(order_id, {
                "order_id": order_id,
                "vendor_order_id": vendor_order_id,
                "order_code": order.get("orderCode"),
                "otd_uuids": otd_uuids,
                "item_keys": item_keys,
                "vendor_item_refs": vendor_item_refs,
                "vendor_total_fen": vendor_total_fen,
                "total_fen": int(args.get("total_fen") or 0),
                "items": cloud_items,
                "total_cups": total_cups,
                "order": order,
                "corp_uuid": corp_uuid,
                "equipment_id": equipment_id,
                "device_sn": device_sn,
                "lang": lang,
                "created_at": time.time(),
            })

        return {
            "ok": True,
            "vendor_order_id": vendor_order_id,
            "vendor_item_refs": vendor_item_refs,
            "qr_code_url": qr_code_url,
            "qr_render_mode": qr_render_mode,
            "expires_in_s": max(duration, 330) if not is_free else duration,
            "display_countdown_s": duration,
            "is_free": is_free,
            "vendor_total_fen": vendor_total_fen,
            "trade_type": trade_type,
            "auto_fulfills_on_pay": True,
            "order_code": order.get("orderCode"),
        }

    def _hosted_query_payment(self, args: dict[str, Any]) -> dict[str, Any]:
        """motus.payable/1 `hosted_query_payment`: poll `POST /api/order/place/status` (spec §4.1-4.2)."""
        order_id = str(args.get("order_id") or "").strip()
        hosted_rec = self._get_hosted_order(order_id)
        vendor_order_id = str(
            args.get("vendor_order_id") or (hosted_rec or {}).get("vendor_order_id") or ""
        ).strip()
        if not vendor_order_id:
            return {"error": "vendor_order_id is required", "error_code": "missing_vendor_order_id"}
        corp_uuid = args.get("corp_uuid") or (hosted_rec or {}).get("corp_uuid")
        equipment_id = parse_equipment_id(args.get("equipment_id") or (hosted_rec or {}).get("equipment_id"))
        device_sn = args.get("device_sn") or (hosted_rec or {}).get("device_sn")
        lang = args.get("lang") or (hosted_rec or {}).get("lang")
        raw = self.client.query_order_payment_status(
            vendor_order_id,
            corp_uuid=corp_uuid,
            equipment_id=equipment_id,
            device_sn=device_sn,
            lang=lang,
        )
        parsed = parse_order_payment_status(raw, expected_order_uuid=vendor_order_id)
        return {
            "ok": True,
            "vendor_order_id": vendor_order_id,
            "currency": "CNY",
            **parsed,
        }

    def _hosted_close_order(self, args: dict[str, Any]) -> dict[str, Any]:
        """motus.payable/1 `hosted_close_order`: verify payment first, then report CLOSED_UNREVOKED.

        Per QarmBot spec §4.2 & §5: there is no WeChat-side close API (even business `tradeState=CLOSED`
        cannot confirm WeChat-side revocation; the QR expires naturally 330s after creation).
        """
        q = self._hosted_query_payment(args)
        if q.get("error"):
            return {"error": q["error"], "outcome": "ERROR"}
        st = str(q.get("state") or "UNKNOWN").upper()
        if st == "PAID":
            return {"ok": True, "outcome": "ALREADY_PAID", "detail": "Vendor payment already settled"}
        return {
            "ok": True,
            "outcome": "CLOSED_UNREVOKED",
            "detail": (
                "ArmCafe cloud does not revoke WeChat QR on cancel (expires naturally after 330s); "
                "hide QR locally and continue late-payment polling"
            ),
        }

    def _hosted_refund(self, args: dict[str, Any]) -> dict[str, Any]:
        """motus.payable/1 `hosted_refund`: refund targeted otdUUIDs via `/order/tradeDetail/refund`."""
        order_id = str(args.get("order_id") or "").strip()
        hosted_rec = self._get_hosted_order(order_id)
        vendor_order_id = str(
            args.get("vendor_order_id") or (hosted_rec or {}).get("vendor_order_id") or ""
        ).strip()
        if not vendor_order_id:
            return {"ok": False, "status": "FAILED", "error": "vendor_order_id is required"}

        corp_uuid = args.get("corp_uuid") or (hosted_rec or {}).get("corp_uuid")
        target_otds: list[str] = []
        raw_refs = args.get("vendor_item_refs")
        if isinstance(raw_refs, dict) and raw_refs:
            for ik, val in raw_refs.items():
                parts = [p.strip() for p in str(val or "").split(",") if p.strip()]
                if len(parts) > 1:
                    return {
                        "ok": False,
                        "status": "FAILED",
                        "error": (
                            f"item_key={ik!r} maps to {len(parts)} otdUUIDs; ArmCafe /order/tradeDetail/refund "
                            "requires 1:1 item_key -> single otdUUID mapping to prevent over-refunding cups"
                        ),
                    }
                for part in parts:
                    if part not in target_otds:
                        target_otds.append(part)
        if not target_otds and hosted_rec:
            req_keys = list(args.get("item_keys") or [])
            if req_keys:
                rec_refs = hosted_rec.get("vendor_item_refs") or {}
                for ik in req_keys:
                    parts = [p.strip() for p in str(rec_refs.get(ik) or "").split(",") if p.strip()]
                    if len(parts) > 1:
                        return {
                            "ok": False,
                            "status": "FAILED",
                            "error": (
                                f"item_key={ik!r} maps to {len(parts)} otdUUIDs; ArmCafe /order/tradeDetail/refund "
                                "requires 1:1 item_key -> single otdUUID mapping to prevent over-refunding cups"
                            ),
                        }
                    for part in parts:
                        if part not in target_otds:
                            target_otds.append(part)
            else:
                target_otds = [str(u) for u in (hosted_rec.get("otd_uuids") or []) if u]

        if not target_otds:
            return {"ok": False, "status": "FAILED", "error": "No otdUUIDs found to refund"}

        # ArmCafe `/order/tradeDetail/refund` refunds 100% of each `otdUUID` and has no amount
        # parameter; reject sub-order partial-amount requests when all cups are targeted so we
        # never silently over-refund a customer beyond `refund_fen`.
        req_refund_fen = int(args.get("refund_fen") or 0)
        req_total_fen = int(args.get("total_fen") or 0)
        if req_total_fen <= 0 and hosted_rec:
            req_total_fen = int(hosted_rec.get("vendor_total_fen") or hosted_rec.get("total_fen") or 0)
        all_recorded_otds = [str(u) for u in ((hosted_rec or {}).get("otd_uuids") or []) if u]
        if (
            req_refund_fen > 0
            and req_total_fen > 0
            and all_recorded_otds
            and set(target_otds) == set(all_recorded_otds)
            and req_refund_fen != req_total_fen
        ):
            return {
                "ok": False,
                "status": "FAILED",
                "error": (
                    f"Partial-amount refund ({req_refund_fen} fen != order total {req_total_fen} fen) "
                    "is unsupported by ArmCafe full-cup /order/tradeDetail/refund API"
                ),
            }

        refunded: list[str] = []
        for otd in target_otds:
            try:
                self.client.refund_order(vendor_order_id, otd, refund_type="ITEM", corp_uuid=corp_uuid)
                refunded.append(otd)
            except Exception as exc:
                return {
                    "ok": False,
                    "status": "FAILED",
                    "error": f"refund_order failed for otdUUID={otd} (succeeded={refunded}): {exc}",
                    "refunded_otd_uuids": refunded,
                }
        return {
            "ok": True,
            "status": "SUCCEEDED",
            "provider_refund_id": f"{vendor_order_id}:{','.join(refunded)}"[:120],
            "refunded_otd_uuids": refunded,
            "detail": f"Refunded {len(refunded)} cup(s) via /order/tradeDetail/refund",
        }

    def _start_make(self, args: dict[str, Any]) -> dict[str, Any]:
        corp_uuid = args.get("corp_uuid")
        equipment_id = parse_equipment_id(args.get("equipment_id"))
        lang = args.get("lang")
        timeout_s = float(args.get("order_timeout_s", self._order_timeout_s) or self._order_timeout_s)
        if timeout_s < 10.0 or timeout_s > self._order_timeout_s:
            raise ValueError(f"order_timeout_s must be within [10, {int(self._order_timeout_s)}]")

        if self._notify is None:
            validate_acp_config()

        # Verify payment grant BEFORE touching cloud or acquiring busy lock.
        # For definitely-pre-dispatch grant rejections when a grant was supplied (expired,
        # quote_hash_mismatch, invalid_format, tool_mismatch, alg_mismatch), return structured
        # PRE_DISPATCH_REJECTED so Core immediately triggers DISPATCH_DEFINITELY_NOT_SENT
        # instead of stalling in NEEDS_RECONCILIATION. Keep missing_grant / bad_signature /
        # grant_replayed / ledger errors raising PaymentGrantError (fail closed).
        try:
            grant_info, locked_prices_fen, dup_record = self._verify_payment_grant_for_make(args)
        except PaymentGrantError as exc:
            if args.get("_payment_grant") is not None and exc.code in (
                "expired", "quote_hash_mismatch", "invalid_format", "tool_mismatch", "alg_mismatch",
            ):
                return {
                    "error": str(exc),
                    "error_code": "PRE_DISPATCH_REJECTED",
                    "grant_error_code": exc.code,
                }
            raise
        if dup_record is not None:
            return {
                "state": "running" if dup_record.get("status") in ("reserved", "dispatching", "running") else dup_record.get("status", "completed"),
                "idempotent_replay": True,
                "order_id": dup_record.get("order_id"),
                "action_id": dup_record.get("action_id") or "",
                "order_code": dup_record.get("order_code"),
                "order_uuid": dup_record.get("order_uuid"),
                "otd_uuids": list(dup_record.get("otd_uuids") or []),
                "item_outcomes": list(dup_record.get("item_outcomes") or []),
            }

        commerce_order_id = str(grant_info["order_id"]) if grant_info else None
        commerce_grant_jti = str(grant_info["jti"]) if grant_info else None
        fulfill_nonce = str(grant_info["fulfill_nonce"]) if grant_info else None

        early_reject: tuple[str, str] | None = None
        with self._lock:
            if self._order_shutdown_event.is_set():
                if commerce_order_id and commerce_grant_jti:
                    early_reject = ("coffee driver is shutting down", "PRE_DISPATCH_UNAVAILABLE")
                else:
                    raise RuntimeError("coffee driver is shutting down")
            elif self._order_in_progress or self._active_order is not None:
                if commerce_order_id and commerce_grant_jti:
                    early_reject = ("coffee_maker already has an active order", "PRE_DISPATCH_BUSY")
                else:
                    raise CoffeeBusyError("coffee_maker already has an active order")
            else:
                self._order_in_progress = True
                self._in_flight_commerce_order_id = commerce_order_id
        if early_reject is not None:
            self._safe_release_unused_reservation(commerce_order_id, commerce_grant_jti)
            return {"error": early_reject[0], "error_code": early_reject[1]}

        action_id: str | None = None
        pre_dispatch_phase = True
        vendor_order_ref = args.get("_vendor_order_ref")
        try:
            if vendor_order_ref is not None:
                # Hosted-payment anti-double-brew path: Core verified payment on a vendor order
                # already created during `hosted_create_order`. Verify the order_id -> vendor_order_id
                # binding against our local ledger, SKIP calling client.create_order() a second time
                # (and skip is_busy since vendor cloud may already be brewing THIS exact order),
                # and immediately attach otdstatus polling + ACP completion reporting!
                ref_vid = (
                    str(vendor_order_ref.get("vendor_order_id") or "").strip()
                    if isinstance(vendor_order_ref, dict) else ""
                )
                hosted_rec = self._get_hosted_order(commerce_order_id)
                if not (commerce_order_id and commerce_grant_jti and ref_vid):
                    with self._lock:
                        self._order_in_progress = False
                        self._in_flight_commerce_order_id = None
                    return {
                        "error": f"Hosted _vendor_order_ref missing required fields for order={commerce_order_id}",
                        "error_code": "AMBIGUOUS",
                    }
                if self._hosted_orders_corrupt or hosted_rec is None:
                    # CRITICAL money-safety invariant: with auto_fulfills_on_pay=True the vendor
                    # cloud ALREADY created & accepted this paid order. If our local hosted-orders
                    # file was lost or corrupted, NEVER return PRE_DISPATCH_REJECTED (which would
                    # auto-refund a brewing cup) and NEVER release the reservation — mark AMBIGUOUS!
                    with self._lock:
                        self._order_in_progress = False
                        self._in_flight_commerce_order_id = None
                    if commerce_order_id:
                        try:
                            self._grant_verifier.update_order_record(
                                commerce_order_id, status="ambiguous", order_uuid=ref_vid,
                            )
                        except (PaymentGrantError, OSError):
                            pass
                    return {
                        "error": (
                            f"Local hosted order record missing/corrupted for already-paid order={commerce_order_id} "
                            f"(vendor_order_id={ref_vid!r}); escalating AMBIGUOUS instead of blind-refunding"
                        ),
                        "error_code": "AMBIGUOUS",
                    }
                if str(hosted_rec.get("vendor_order_id") or "") != ref_vid:
                    with self._lock:
                        self._order_in_progress = False
                        self._in_flight_commerce_order_id = None
                    self._safe_release_unused_reservation(commerce_order_id, commerce_grant_jti)
                    return {
                        "error": (
                            f"Hosted _vendor_order_ref mismatch for order={commerce_order_id} "
                            f"(expected={hosted_rec.get('vendor_order_id')!r}, got={ref_vid!r})"
                        ),
                        "error_code": "PRE_DISPATCH_REJECTED",
                    }
                order = dict(hosted_rec.get("order") or {"orderUUID": ref_vid, "orderCode": hosted_rec.get("order_code")})
                otd_uuids = [str(u) for u in (hosted_rec.get("otd_uuids") or []) if u]
                item_keys = [str(k) for k in (hosted_rec.get("item_keys") or [])]
                cloud_items = list(hosted_rec.get("items") or [])
                total_cups = int(hosted_rec.get("total_cups") or len(otd_uuids) or 1)
                if hosted_rec.get("corp_uuid") is not None:
                    corp_uuid = hosted_rec["corp_uuid"]
                if hosted_rec.get("equipment_id") is not None:
                    equipment_id = hosted_rec["equipment_id"]
                pre_dispatch_phase = False
            else:
                busy_info = self.client.is_busy(corp_uuid=corp_uuid, equipment_id=equipment_id)
                with self._lock:
                    self._last_busy = busy_info
                if busy_info["status"] != 200:
                    msg = f"coffee machine not ready: status={busy_info['status']} ({busy_info['status_label']})"
                    if commerce_order_id and commerce_grant_jti:
                        with self._lock:
                            self._order_in_progress = False
                            self._in_flight_commerce_order_id = None
                        self._safe_release_unused_reservation(commerce_order_id, commerce_grant_jti)
                        code = "PRE_DISPATCH_BUSY" if busy_info["status"] == 423 else "PRE_DISPATCH_UNAVAILABLE"
                        return {"error": msg, "error_code": code}
                    raise CoffeeApiError(msg, code=busy_info["status"], payload=busy_info)

                try:
                    resolved_items, total_cups = self._resolve_order_items(
                        args,
                        machine_status=busy_info["status"],
                        corp_uuid=corp_uuid,
                        equipment_id=equipment_id,
                        locked_prices_fen=locked_prices_fen,
                    )
                except ValueError as exc:
                    if commerce_order_id and commerce_grant_jti:
                        with self._lock:
                            self._order_in_progress = False
                            self._in_flight_commerce_order_id = None
                        self._safe_release_unused_reservation(commerce_order_id, commerce_grant_jti)
                        return {"error": str(exc), "error_code": "PRE_DISPATCH_REJECTED"}
                    raise
                item_keys = []
                cloud_items = []
                for idx, it in enumerate(resolved_items):
                    ik = str(it.get("_item_key") or f"item_{idx}")
                    cnt = int(it.get("count", 1) or 1)
                    for _ in range(cnt):
                        item_keys.append(ik)
                    cloud_items.append({k: v for k, v in it.items() if not str(k).startswith("_")})

                # Persist 'dispatching' right before create_order, flipping pre_dispatch_phase = False
                # only after the ledger write succeeds so a write failure still releases the unused
                # pre-dispatch reservation cleanly (create_order has not been invoked yet).
                if commerce_order_id:
                    updated_rec = self._grant_verifier.update_order_record(commerce_order_id, status="dispatching")
                    if updated_rec is None:
                        print(
                            f"[armcafe] WARNING: grant ledger record missing before create_order for order={commerce_order_id}",
                            flush=True,
                        )
                pre_dispatch_phase = False
                order = self.client.create_order(
                    cloud_items,
                    corp_uuid=corp_uuid,
                    equipment_id=equipment_id,
                    lang=lang,
                )
                otd_uuids = [
                    str(it["otdUUID"])
                    for it in (order.get("items") or [])
                    if isinstance(it, dict) and it.get("otdUUID")
                ]
            action_id = f"coffee_make_{uuid.uuid4().hex[:12]}"
            self._completion_gate.open(action_id)
            admitted = AdmittedAction(action_id)
            order_record = {
                "action_id": action_id,
                "commerce_order_id": commerce_order_id,
                "fulfill_nonce": fulfill_nonce,
                "order_code": order.get("orderCode"),
                "order_uuid": order.get("orderUUID"),
                "otd_uuids": otd_uuids,
                "otd_states": {u: "WAIT_MAKE" for u in otd_uuids},
                "item_keys": item_keys,
                "items": cloud_items,
                "total_cups": total_cups,
                "started_at": time.time(),
                "status": "running",
            }
            if commerce_order_id:
                self._grant_verifier.update_order_record(
                    commerce_order_id,
                    status="running",
                    action_id=action_id,
                    order_code=order.get("orderCode"),
                    order_uuid=order.get("orderUUID"),
                    otd_uuids=otd_uuids,
                    otd_states=dict(order_record["otd_states"]),
                    item_keys=item_keys,
                    corp_uuid=corp_uuid,
                    equipment_id=equipment_id,
                )
            with self._lock:
                self._active_order = order_record

            def worker() -> None:
                deadline = time.time() + timeout_s
                final_status = "error"
                error_msg = ""
                otd_states = dict(order_record["otd_states"])
                try:
                    if not otd_uuids:
                        final_status = "error"
                        error_msg = "order response missing otdUUID"
                    else:
                        last_poll_error = ""
                        while not self._order_shutdown_event.is_set():
                            all_terminal = True
                            first_failed: tuple[str, str] | None = None
                            transient_error = ""
                            permanent_error = ""
                            for uid in otd_uuids:
                                cur_st = otd_states[uid]
                                if cur_st == "SUCCESS":
                                    continue
                                if cur_st in TERMINAL_FAILURE_STATES:
                                    if first_failed is None:
                                        first_failed = (uid, cur_st)
                                    continue
                                try:
                                    res = self.client.query_otd_status(
                                        uid,
                                        corp_uuid=corp_uuid,
                                        equipment_id=equipment_id,
                                    )
                                except Exception as exc:
                                    formatted = self._format_cloud_error(exc)
                                    if not self._is_transient_poll_error(exc):
                                        permanent_error = formatted
                                    else:
                                        transient_error = formatted
                                    all_terminal = False
                                    break
                                st = str(res.get("makeState") or res.get("state") or "WAIT_MAKE").upper()
                                otd_states[uid] = st
                                if st in TERMINAL_FAILURE_STATES:
                                    if first_failed is None:
                                        first_failed = (uid, st)
                                elif st != "SUCCESS":
                                    all_terminal = False
                            if permanent_error:
                                final_status = "error"
                                error_msg = f"order polling failed with non-retryable error: {permanent_error}"
                                break
                            if transient_error:
                                last_poll_error = transient_error
                            else:
                                last_poll_error = ""
                            with self._lock:
                                if self._active_order is not None:
                                    self._active_order["otd_states"] = dict(otd_states)
                            # Poll ALL cups to terminal state before emitting completion so multi-cup
                            # orders report accurate per-cup item_outcomes for exact partial refunds.
                            if all_terminal:
                                if first_failed is not None:
                                    final_status = "error"
                                    error_msg = f"cup {first_failed[0]} entered terminal state {first_failed[1]}"
                                else:
                                    final_status = "completed"
                                break
                            if time.time() >= deadline:
                                final_status = "error"
                                if last_poll_error:
                                    error_msg = (
                                        f"order polling timed out after {timeout_s:g}s "
                                        f"(last error: {last_poll_error})"
                                    )
                                else:
                                    error_msg = f"order polling timed out after {timeout_s:g}s"
                                break
                            self._order_shutdown_event.wait(self._order_poll_interval_s)
                        else:
                            final_status = "cancelled"
                            error_msg = "driver shut down during coffee polling"
                except Exception as exc:
                    final_status = "error"
                    error_msg = self._format_cloud_error(exc)
                finally:
                    item_outcomes = self._build_item_outcomes(item_keys, otd_uuids, otd_states, error_msg)
                    result_payload: dict[str, Any] = {
                        "order_code": order.get("orderCode"),
                        "order_uuid": order.get("orderUUID"),
                        "otd_uuids": list(otd_uuids),
                        "otd_states": dict(otd_states),
                        "item_outcomes": item_outcomes,
                        "total_cups": total_cups,
                        "status": final_status,
                    }
                    if commerce_order_id:
                        result_payload["order_id"] = commerce_order_id
                    if fulfill_nonce:
                        result_payload["fulfill_nonce"] = fulfill_nonce
                    if error_msg:
                        result_payload["error"] = error_msg
                    if commerce_order_id:
                        cls_status = self._classify_outcomes_status(item_outcomes) if otd_uuids else "failed"
                        try:
                            self._grant_verifier.update_order_record(
                                commerce_order_id,
                                otd_states=dict(otd_states),
                                item_outcomes=item_outcomes,
                                status=cls_status,
                            )
                        except (PaymentGrantError, OSError) as exc:
                            # Never let a ledger write failure wedge _order_in_progress or drop ACP completion.
                            print(
                                f"[armcafe] CRITICAL: failed to persist final grant ledger state for "
                                f"order={commerce_order_id}: {type(exc).__name__}: {exc}",
                                flush=True,
                            )
                    with self._lock:
                        finished = dict(order_record)
                        finished["otd_states"] = dict(otd_states)
                        finished["item_outcomes"] = item_outcomes
                        finished["status"] = final_status
                        finished["finished_at"] = time.time()
                        if error_msg:
                            finished["error"] = error_msg
                        self._last_order = finished
                        self._active_order = None
                        self._order_in_progress = False
                        self._in_flight_commerce_order_id = None
                        if self._order_thread is threading.current_thread():
                            self._order_thread = None
                    self._emit_completion(action_id, final_status, result_payload)

            order_thread = threading.Thread(target=worker, daemon=True, name=f"coffee_{action_id}")
            with self._lock:
                self._order_thread = order_thread
            try:
                order_thread.start()
            except Exception as exc:
                err_msg = (
                    f"cloud order was accepted (order_code={order.get('orderCode')}, "
                    f"order_uuid={order.get('orderUUID')}, otd_uuids={otd_uuids}) "
                    f"but tracking thread failed to start ({type(exc).__name__}: {exc}); "
                    "do not blindly retry without checking status"
                )
                with self._lock:
                    finished = dict(order_record)
                    finished["status"] = "error"
                    finished["finished_at"] = time.time()
                    finished["error"] = err_msg
                    self._last_order = finished
                    if self._order_thread is order_thread:
                        self._order_thread = None
                raise RuntimeError(err_msg) from exc
            return {
                "state": "running",
                "action_id": admitted,
                "expected_duration_s": timeout_s,
                "order_code": order.get("orderCode"),
                "order_uuid": order.get("orderUUID"),
                "otd_uuids": otd_uuids,
                "item_count": len(cloud_items),
                "total_cups": total_cups,
                "order": order,
                **({"order_id": commerce_order_id} if commerce_order_id else {}),
            }
        except Exception:
            if action_id is not None:
                self._completion_gate.close(action_id)
            with self._lock:
                self._active_order = None
                self._order_in_progress = False
                self._in_flight_commerce_order_id = None
            if pre_dispatch_phase:
                self._safe_release_unused_reservation(commerce_order_id, commerce_grant_jti)
            raise

    def _start_try_make(self, args: dict[str, Any]) -> dict[str, Any]:
        if args.get("incafe_make_config_id") is None:
            raise ValueError("incafe_make_config_id is required")
        cfg_id = int(args["incafe_make_config_id"])
        if cfg_id < 1:
            raise ValueError("incafe_make_config_id must be a positive integer >= 1")
        corp_uuid = args.get("corp_uuid")
        eq_id = parse_equipment_id(args.get("equipment_id"))
        timeout_s = float(args.get("order_timeout_s", self._order_timeout_s) or self._order_timeout_s)
        if timeout_s < 10.0 or timeout_s > self._order_timeout_s:
            raise ValueError(f"order_timeout_s must be within [10, {int(self._order_timeout_s)}]")

        if self._notify is None:
            validate_acp_config()

        with self._lock:
            if self._order_shutdown_event.is_set():
                raise RuntimeError("coffee driver is shutting down")
            if self._order_in_progress or self._active_order is not None:
                raise CoffeeBusyError("coffee_machine already has an active brew/order")
            self._order_in_progress = True
            self._in_flight_commerce_order_id = None

        action_id: str | None = None
        try:
            busy_info = self.client.is_busy(corp_uuid=corp_uuid, equipment_id=eq_id)
            with self._lock:
                self._last_busy = busy_info
            if busy_info["status"] != 200:
                raise CoffeeApiError(
                    f"coffee machine not ready: status={busy_info['status']} ({busy_info['status_label']})",
                    code=busy_info["status"],
                    payload=busy_info,
                )

            flower_url = self._resolve_flower_url(args)
            res = self.client.try_make(
                incafe_make_config_id=cfg_id,
                name=str(args.get("name", "") or ""),
                size=str(args.get("size", "") or ""),
                bean_type=str(args.get("bean_type", "") or ""),
                flower=flower_url,
                equipment_id=eq_id,
            )

            action_id = f"coffee_try_make_{uuid.uuid4().hex[:12]}"
            self._completion_gate.open(action_id)
            admitted = AdmittedAction(action_id)
            order_record = {
                "action_id": action_id,
                "kind": "try_make",
                "incafe_make_config_id": cfg_id,
                "equipment_id": res.get("equipment_id"),
                "started_at": time.time(),
                "status": "running",
            }
            with self._lock:
                self._active_order = order_record

            def worker() -> None:
                deadline = time.time() + timeout_s
                final_status = "completed"
                error_msg = ""
                last_status: dict[str, Any] = {}
                try:
                    # Poll isBusy using semantic busy/idle fields: require observing busy
                    # before reporting completed on return to idle, and tolerate transient
                    # network/cloud errors until the polling deadline.
                    saw_busy = False
                    last_poll_error = ""
                    while not self._order_shutdown_event.is_set():
                        self._order_shutdown_event.wait(self._order_poll_interval_s)
                        if self._order_shutdown_event.is_set():
                            final_status = "cancelled"
                            error_msg = "driver shut down during try_make polling"
                            break
                        try:
                            info = self.client.is_busy(corp_uuid=corp_uuid, equipment_id=eq_id)
                            last_poll_error = ""
                        except Exception as exc:
                            last_poll_error = self._format_cloud_error(exc)
                            if not self._is_transient_poll_error(exc):
                                final_status = "error"
                                error_msg = f"try_make polling failed with non-retryable error: {last_poll_error}"
                                break
                            if time.time() >= deadline:
                                final_status = "error"
                                error_msg = (
                                    f"try_make polling timed out after {timeout_s:g}s "
                                    f"(last error: {last_poll_error})"
                                )
                                break
                            continue
                        last_status = info
                        with self._lock:
                            self._last_busy = info
                        if info.get("busy"):
                            saw_busy = True
                        elif info.get("idle"):
                            if saw_busy:
                                final_status = "completed"
                                break
                        else:
                            final_status = "error"
                            error_msg = (
                                f"machine reported status={info.get('status')} "
                                f"({info.get('status_label', 'unknown')}) during try_make"
                            )
                            break
                        if time.time() >= deadline:
                            final_status = "error"
                            if not saw_busy:
                                error_msg = f"try_make timed out after {timeout_s:g}s without machine entering busy state"
                            else:
                                error_msg = f"try_make polling timed out after {timeout_s:g}s"
                            break
                    else:
                        final_status = "cancelled"
                        error_msg = "driver shut down during try_make polling"
                except Exception as exc:
                    final_status = "error"
                    error_msg = self._format_cloud_error(exc)
                finally:
                    result_payload: dict[str, Any] = {
                        "action_id": action_id,
                        "kind": "try_make",
                        "incafe_make_config_id": cfg_id,
                        "equipment_id": res.get("equipment_id"),
                        "machine": last_status,
                    }
                    if error_msg:
                        result_payload["error"] = error_msg
                    with self._lock:
                        finished = dict(self._active_order or order_record)
                        finished["status"] = final_status
                        finished["finished_at"] = time.time()
                        if error_msg:
                            finished["error"] = error_msg
                        self._last_order = finished
                        self._active_order = None
                        self._order_in_progress = False
                        self._in_flight_commerce_order_id = None
                        if self._order_thread is threading.current_thread():
                            self._order_thread = None
                    self._emit_completion(action_id, final_status, result_payload, source="coffee_ops")

            order_thread = threading.Thread(target=worker, daemon=True, name=f"coffee_{action_id}")
            with self._lock:
                self._order_thread = order_thread
            try:
                order_thread.start()
            except Exception as exc:
                err_msg = (
                    f"cloud try_make was accepted (incafe_make_config_id={cfg_id}, "
                    f"equipment_id={res.get('equipment_id')}) "
                    f"but tracking thread failed to start ({type(exc).__name__}: {exc}); "
                    "do not blindly retry without checking machine status"
                )
                with self._lock:
                    finished = dict(order_record)
                    finished["status"] = "error"
                    finished["finished_at"] = time.time()
                    finished["error"] = err_msg
                    self._last_order = finished
                    if self._order_thread is order_thread:
                        self._order_thread = None
                raise RuntimeError(err_msg) from exc
            out: dict[str, Any] = {
                "state": "running",
                "action_id": admitted,
                "expected_duration_s": timeout_s,
                "result": res,
            }
            if flower_url:
                out["flower"] = flower_url
            return out
        except Exception:
            if action_id is not None:
                self._completion_gate.close(action_id)
            with self._lock:
                self._active_order = None
                self._order_in_progress = False
                self._in_flight_commerce_order_id = None
            raise

    def dispatch(self, action: str, args: dict[str, Any] | None = None) -> dict[str, Any] | None:
        args = dict(args or {})
        tool_name = str(args.get("_tool_name", action)).strip()
        action = str(action or "status").strip().lower()
        if tool_name not in ("coffee_maker", "coffee_ops"):
            return None
        if action == tool_name:
            action = "info"
        if action == "config":
            if tool_name != "coffee_ops":
                return {
                    "state": "unsupported",
                    "message": f"action='config' is only supported on coffee_ops, not {tool_name}",
                }
            if "base_url" in args and str(args.get("base_url") or "").strip():
                raise ValueError("base_url can only be configured via ARMCAFE_API_BASE_URL environment variable")
            if "price_overrides_json" in args:
                raise ValueError(
                    "price_overrides_json is not a coffee_ops setting; "
                    "use coffee_ops.set_price / clear_price (with ops_password) or ARMCAFE_PRICE_OVERRIDES_JSON"
                )
            has_cfg_keys = any(k in args for k in _CONFIG_KEYS)
            if has_cfg_keys:
                summary = self.client.reconfigure(
                    account=args.get("account"),
                    password=args.get("password"),
                    corp_uuid=args.get("corp_uuid"),
                    wxmini_admin_token=args.get("wxmini_admin_token"),
                    equipment_id=args.get("equipment_id"),
                    lang=args.get("lang"),
                )
                if "ops_password" in args:
                    new_ops_pwd = str(args.get("ops_password") or "").strip()
                    if new_ops_pwd:
                        with self._lock:
                            self._ops_password = new_ops_pwd
                if any(args.get(key) for key in ("account", "password", "corp_uuid", "equipment_id", "lang")):
                    with self._lock:
                        self._off_sale_refresh_at = 0.0
                        self._last_full_menu = []
                        self._last_menu = []
                        self._last_menu_success = None
                        wake_event = self._menu_wake_event
                    self._menu_changed()
                    wake_event.set()
            else:
                summary = self.client.config_summary()
            return {"state": "configured", "coffee": summary}
        if action == "start":
            if "base_url" in args and str(args.get("base_url") or "").strip():
                raise ValueError("base_url can only be configured via ARMCAFE_API_BASE_URL environment variable")
            forbidden = [k for k in _START_FORBIDDEN_CONFIG_KEYS if k in args]
            if forbidden:
                raise ValueError(
                    f"configuration keys {forbidden} cannot be passed to action='start'; use coffee_ops config"
                )

        if tool_name == "coffee_maker":
            if action == "info":
                with self._lock:
                    is_active = "coffee_maker" in self._active_tools
                    order_active = self._order_in_progress or self._active_order is not None
                return {
                    "state": "ready" if is_active else "idle",
                    "tool": "coffee_maker",
                    "configured": self.client.configured,
                    "config": self.client.config_summary(),
                    "max_cups_per_order": self._max_cups_per_order,
                    "order_in_progress": order_active,
                    **self.acp_status(),
                }
            if action == "start":
                self.start_card("coffee_maker")
                return {"state": "ready", "configured": self.client.configured}
            if action == "stop":
                self.set_tool_active("coffee_maker", False)
                return {"state": "idle"}
            if action == "menu":
                eq_id = parse_equipment_id(args.get("equipment_id"))
                state = args.get("state")
                state_filter = 1 if state in (None, "") else int(state)
                if state_filter not in (0, 1, 2):
                    raise ValueError("state must be 0 (Off sale), 1 (On sale), or 2 (Available)")
                target = {"corp_uuid": args.get("corp_uuid"), "equipment_id": eq_id}
                menu = self.client.query_menu(**target, state=min(state_filter, 1))
                if state_filter == 0 and not any(target.values()):
                    with self._lock:
                        full_menu = self._merge_full_menu(self._last_menu, menu)
                        changed = full_menu != self._last_full_menu
                        self._last_full_menu = full_menu
                        self._off_sale_refresh_at = time.monotonic() + 60
                    if changed:
                        self._menu_changed()
                if state_filter:
                    menu = self._check_menu_availability(menu, **target)
                    if state_filter == 2:
                        menu = [item for item in menu if item["availability"] == "available"]
                return {"state": "ok", "count": len(menu), "menu": self._menu_with_prices(menu)}
            if action == "status":
                otd_uuid = args.get("otd_uuid")
                if otd_uuid:
                    eq_id = parse_equipment_id(args.get("equipment_id"))
                    otd = self.client.query_otd_status(
                        str(otd_uuid),
                        corp_uuid=args.get("corp_uuid"),
                        equipment_id=eq_id,
                    )
                    return {"state": "ok", "otd_uuid": str(otd_uuid), "otd": otd}
                return {"state": "ok", **self._refresh_state()}
            if action == "catalog":
                return self._catalog(args)
            if action == "quote":
                return self._quote_order(args)
            if action == "fulfill_status":
                return self._fulfill_status(args)
            if action == "hosted_create_order":
                return self._hosted_create_order(args)
            if action == "hosted_query_payment":
                return self._hosted_query_payment(args)
            if action == "hosted_close_order":
                return self._hosted_close_order(args)
            if action == "hosted_refund":
                return self._hosted_refund(args)
            if action in ("make", "make_latte_art", "make_batch"):
                return self._start_make({**args, "action": action})
            raise ValueError(f"unsupported coffee_maker action: {action}")

        return dispatch_ops(self, action, args)

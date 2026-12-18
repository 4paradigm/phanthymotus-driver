"""ArmCafe cloud coffee machine plugin (coffee_state, coffee_menu, coffee_maker, coffee_ops)."""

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
from typing import Any, Callable, Iterator

from common.snapshot_archive import AdmittedAction, CompletionGate, acp_notify

if __package__:
    from .coffee_client import (  # noqa: TID252
        BUSY_STATUS_DESCRIPTIONS,
        CoffeeApiClient,
        CoffeeApiError,
    )
    from .coffee_ops import dispatch_ops
    from .coffee_schemas import build_coffee_tools
else:
    from coffee_client import (  # type: ignore[no-redef]
        BUSY_STATUS_DESCRIPTIONS,
        CoffeeApiClient,
        CoffeeApiError,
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
    # Rules reflect the deployed ArmCafe menu and material codes.
    # Older menu responses can omit the vendor recipe type.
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
    """Provides coffee_state (sensor), coffee_menu (sensor), coffee_maker (actuator), and coffee_ops (actuator)."""

    PREFIX = "coffee"

    def __init__(
        self,
        config: dict[str, Any],
        namespace: str = "qarmbot_armcafe",
        ros2: Any = None,
        *,
        client: CoffeeApiClient | None = None,
        tools_changed: Callable[[], None] | None = None,
        notify: Callable[[str, str, dict[str, Any]], None] | None = None,
    ):
        self.config = config or {}
        cfg = self.config.get("coffee", {})
        self.client = client if client is not None else CoffeeApiClient(self.config)
        self._ros2 = ros2
        self._namespace = namespace.strip("/") or "qarmbot_armcafe"

        self._poll_interval_s = max(0.5, float(cfg.get("poll_interval_s", 3.0) or 3.0))
        self._menu_poll_interval_s = max(0.5, float(cfg.get("menu_poll_interval_s", 3.0) or 3.0))
        self._order_poll_interval_s = max(1.0, float(cfg.get("order_poll_interval_s", 2.0) or 2.0))
        self._order_timeout_s = max(10.0, float(cfg.get("order_timeout_s", 600.0) or 600.0))
        self._max_cups_per_order = max(1, min(10, int(cfg.get("max_cups_per_order", 10) or 10)))

        self._notify = notify
        self._tools_changed = tools_changed
        self._completion_gate = CompletionGate()
        self._last_state_log_err: str | None = None
        self._last_menu_log_err: str | None = None
        self._last_publish_log_err: str | None = None

        self._lock = threading.RLock()
        self._menu_refresh_lock = threading.RLock()
        self._active_tools: set[str] = set()
        self._state_poller_running = False
        self._menu_poller_running = False
        self._state_stop_event = threading.Event()
        self._menu_stop_event = threading.Event()
        # Separate shutdown event for active cloud-order workers: card-level dispatch('stop')
        # leaves already submitted cloud orders running, while process-level stop() sets this
        # event to cancel workers on driver exit.
        self._order_shutdown_event = threading.Event()
        self._state_poll_thread: threading.Thread | None = None
        self._menu_poll_thread: threading.Thread | None = None
        self._order_thread: threading.Thread | None = None
        self._node = None
        self._state_publisher = None
        self._menu_publisher = None
        self._msg_type = None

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

        self._topics = {
            "coffee_state": [
                {"topic": f"/{self._namespace}/state/coffee_state", "format": "data/json"},
            ],
            "coffee_menu": [
                {"topic": f"/{self._namespace}/state/coffee_menu", "format": "data/json"},
            ],
        }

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
            topics=self._topics,
            max_cups_per_order=self._max_cups_per_order,
            order_timeout_s=self._order_timeout_s,
            name_options=name_options,
            id_options=id_options,
            full_name_options=full_name_options,
            art_options=art_options,
            on_sale_options=on_sale_options,
            off_sale_options=off_sale_options,
        )

    def _ensure_ros_publishers(self) -> None:
        if self._state_publisher is not None or self._ros2 is None:
            return
        try:
            from rclpy.node import Node
            from std_msgs.msg import String

            ctx = getattr(self._ros2, "ctx_core", None) or self._ros2.ctx_robot
            executor = getattr(self._ros2, "executor_core", None) or self._ros2.executor_robot
            self._node = Node("qarmbot_armcafe_coffee", context=ctx)
            self._msg_type = String
            self._state_publisher = self._node.create_publisher(
                String,
                self._topics["coffee_state"][0]["topic"],
                10,
            )
            self._menu_publisher = self._node.create_publisher(
                String,
                self._topics["coffee_menu"][0]["topic"],
                10,
            )
            executor.add_node(self._node)
        except Exception as exc:
            print(f"[coffee_plugin] ROS2 publisher init skipped: {exc}", flush=True)

    def _ensure_state_poller_started(self) -> None:
        with self._lock:
            if self._state_poller_running:
                return
            self._state_poller_running = True
            stop_event = threading.Event()
            self._state_stop_event = stop_event
            self._ensure_ros_publishers()
            self._state_poll_thread = threading.Thread(
                target=self._state_poll_loop,
                args=(stop_event,),
                daemon=True,
                name="qarmbot_coffee_state",
            )
            self._state_poll_thread.start()

    def _stop_state_poller(self) -> None:
        with self._lock:
            self._state_poller_running = False
            self._state_stop_event.set()
            thread = self._state_poll_thread
            self._state_poll_thread = None
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=2.0)

    def _ensure_menu_poller_started(self) -> None:
        with self._lock:
            if self._menu_poller_running:
                return
            self._menu_poller_running = True
            stop_event = threading.Event()
            self._menu_stop_event = stop_event
            self._ensure_ros_publishers()
            self._menu_poll_thread = threading.Thread(
                target=self._menu_poll_loop,
                args=(stop_event,),
                daemon=True,
                name="qarmbot_coffee_menu",
            )
            self._menu_poll_thread.start()

    def _stop_menu_poller(self) -> None:
        with self._lock:
            self._menu_poller_running = False
            self._menu_stop_event.set()
            thread = self._menu_poll_thread
            self._menu_poll_thread = None
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=2.0)

    def start(self) -> None:
        with self._lock:
            self._order_shutdown_event.clear()

    def stop(self) -> None:
        with self._lock:
            self._active_tools.clear()
            self._order_shutdown_event.set()
            order_thread = self._order_thread
        self._stop_state_poller()
        self._stop_menu_poller()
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
    ) -> None:
        self._completion_gate.wait(action_id, timeout=10.0)
        if self._notify is not None:
            self._notify(action_id, status, result)
            return
        # require_ca_cert=True enforces HTTPS + CERT_REQUIRED against AGENT_CORE_CA_CERT
        # with check_hostname=False because Agent Core's self-signed cert has no SAN (README_dev.md).
        acp_notify(
            action_id,
            status,
            result,
            source,
            retries=2,
            verify_ack=True,
            require_ca_cert=True,
        )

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

    def _state_poll_loop(self, stop_event: threading.Event) -> None:
        while not stop_event.is_set():
            if self.client.configured:
                try:
                    self._refresh_state(stop_event=stop_event)
                except Exception as exc:
                    if not stop_event.is_set():
                        self._log_error_transition("_last_state_log_err", "state poll", self._format_cloud_error(exc))
            stop_event.wait(self._poll_interval_s)

    def _menu_poll_loop(self, stop_event: threading.Event) -> None:
        failures = 0
        while not stop_event.is_set():
            if self.client.configured:
                try:
                    payload = self._refresh_menu(stop_event=stop_event)
                    failures = min(4, failures + 1) if payload.get("error") else 0
                except Exception as exc:
                    failures = min(4, failures + 1)
                    if not stop_event.is_set():
                        self._log_error_transition("_last_menu_log_err", "menu poll", self._format_cloud_error(exc))
            stop_event.wait(max(self._menu_poll_interval_s, min(30, self._menu_poll_interval_s * 2 ** failures)))

    def _publish_json(self, publisher: Any, payload: dict[str, Any]) -> None:
        if publisher is None or self._msg_type is None:
            return
        try:
            msg = self._msg_type()
            msg.data = json.dumps(payload, ensure_ascii=False)
            publisher.publish(msg)
            self._log_error_transition("_last_publish_log_err", "ros2 publish", None)
        except Exception as exc:
            self._log_error_transition("_last_publish_log_err", "ros2 publish", type(exc).__name__)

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
                decorated.append({
                    **item,
                    "price": cloud_price if override is None else override,
                    "cloud_price": cloud_price,
                    "price_overridden": override is not None,
                })
            return decorated

    def _menu_changed(self) -> None:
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

    def _publish_menu(self, menu: list[dict[str, Any]]) -> None:
        cells = {}
        for item in menu:
            mid, name, price = self._extract_menu_item_meta(item)
            if name and mid is not None:
                summary = f"¥{price}" if price is not None else "Price unavailable"
                if item["price_overridden"]:
                    summary += f" (cloud: ¥{item['cloud_price']})"
                cells[f"{name} ({mid})"] = summary
        self._publish_json(self._menu_publisher, cells)

    def _refresh_state(
        self,
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
        stop_event: threading.Event | None = None,
    ) -> dict[str, Any]:
        if self.client.configured:
            try:
                busy = self.client.is_busy(corp_uuid=corp_uuid, equipment_id=equipment_id)
                if stop_event is not None and stop_event.is_set():
                    return self._state_payload()
                with self._lock:
                    self._last_busy = busy
                self._log_error_transition("_last_state_log_err", "state poll", None)
            except Exception as exc:
                if stop_event is not None and stop_event.is_set():
                    return self._state_payload()
                err_label = self._format_cloud_error(exc)
                with self._lock:
                    self._last_busy = self._unknown_busy_state(exc)
                self._log_error_transition("_last_state_log_err", "state poll", err_label)
        if stop_event is not None and stop_event.is_set():
            return self._state_payload()
        payload = self._state_payload()
        self._publish_json(self._state_publisher, payload)
        return payload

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
        payload = self._menu_payload()
        self._publish_menu(payload["menu"])
        return payload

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
            else:
                self._active_tools.discard(tool_name)

    def require_authenticated_for_start(self, tool_name: str) -> None:
        self._require_authenticated_for_start(tool_name)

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
        self._publish_menu(self._menu_payload()["menu"])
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
            self._publish_menu(self._menu_payload()["menu"])
            self._menu_changed()
        return result

    def start_try_make(self, args: dict[str, Any]) -> dict[str, Any]:
        return self._start_try_make(args)

    @property
    def ops_password_configured(self) -> bool:
        with self._lock:
            return bool(self._ops_password)

    def verify_ops_password(self, provided: Any, label: str) -> None:
        with self._lock:
            expected = self._ops_password
        if not expected:
            raise ValueError(
                "未配置运维密码，已拒绝受保护操作。请先在 coffee_state 设置中配置 ops_password "
                "或通过环境变量 ARMCAFE_OPS_PASSWORD 注入后再重试。"
                "(ops_password is not configured; refusing protected operation. "
                "Configure ops_password in coffee_state or ARMCAFE_OPS_PASSWORD.)"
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
    def acquire_hardware_op(self, caller: str) -> Iterator[None]:
        """Atomically reserve _order_in_progress for synchronous hardware O&M operations."""
        with self._lock:
            if self._order_in_progress or self._active_order is not None:
                raise CoffeeBusyError(f"{caller} blocked while a coffee brew/order or hardware op is in progress")
            self._order_in_progress = True
        try:
            yield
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

        total_cups = 0
        for entry in raw_items:
            if not isinstance(entry, dict):
                raise ValueError("each entry in items must be an object")
            cnt = int(entry.get("count", 1) or 1)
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
        for entry in raw_items:
            cnt = int(entry.get("count", 1) or 1)
            mid = entry.get("makeConfigId")
            if mid is None:
                mid = entry.get("make_config_id")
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
            # strictly by coffee_state config overrides or the live menu.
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
            resolved.append(resolved_item)
        if any(printable_items):
            default_flower = self._resolve_flower_url(args)
            for item, entry, printable in zip(resolved, raw_items, printable_items):
                if printable:
                    flower_url = self._resolve_flower_url(entry, default_flower=default_flower)
                    if not flower_url:
                        raise ValueError("A custom image is required for printable drinks")
                    item["flower"] = flower_url
        return resolved, total_cups

    def _start_make(self, args: dict[str, Any]) -> dict[str, Any]:
        corp_uuid = args.get("corp_uuid")
        equipment_id = int(args["equipment_id"]) if args.get("equipment_id") is not None else None
        lang = args.get("lang")
        timeout_s = float(args.get("order_timeout_s", self._order_timeout_s) or self._order_timeout_s)
        if timeout_s < 10.0 or timeout_s > self._order_timeout_s:
            raise ValueError(f"order_timeout_s must be within [10, {int(self._order_timeout_s)}]")

        if self._notify is None:
            validate_acp_config()

        with self._lock:
            if self._order_shutdown_event.is_set():
                raise RuntimeError("coffee driver is shutting down")
            if self._order_in_progress or self._active_order is not None:
                raise CoffeeBusyError("coffee_maker already has an active order")
            self._order_in_progress = True

        action_id: str | None = None
        try:
            busy_info = self.client.is_busy(corp_uuid=corp_uuid, equipment_id=equipment_id)
            with self._lock:
                self._last_busy = busy_info
            if busy_info["status"] != 200:
                raise CoffeeApiError(
                    f"coffee machine not ready: status={busy_info['status']} ({busy_info['status_label']})",
                    code=busy_info["status"],
                    payload=busy_info,
                )

            resolved_items, total_cups = self._resolve_order_items(
                args,
                machine_status=busy_info["status"],
                corp_uuid=corp_uuid,
                equipment_id=equipment_id,
            )
            order = self.client.create_order(
                resolved_items,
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
                "order_code": order.get("orderCode"),
                "order_uuid": order.get("orderUUID"),
                "otd_uuids": otd_uuids,
                "otd_states": {u: "WAIT_MAKE" for u in otd_uuids},
                "items": resolved_items,
                "total_cups": total_cups,
                "started_at": time.time(),
                "status": "running",
            }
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
                            all_done = True
                            failed_uid = None
                            transient_error = ""
                            permanent_error = ""
                            for uid in otd_uuids:
                                if otd_states[uid] == "SUCCESS":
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
                                    all_done = False
                                    break
                                st = str(res.get("makeState") or res.get("state") or "WAIT_MAKE").upper()
                                otd_states[uid] = st
                                if st in TERMINAL_FAILURE_STATES:
                                    failed_uid = (uid, st)
                                    break
                                if st != "SUCCESS":
                                    all_done = False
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
                            if failed_uid is not None:
                                final_status = "error"
                                error_msg = f"cup {failed_uid[0]} entered terminal state {failed_uid[1]}"
                                break
                            if all_done:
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
                    result_payload = {
                        "order_code": order.get("orderCode"),
                        "order_uuid": order.get("orderUUID"),
                        "otd_uuids": list(otd_uuids),
                        "otd_states": dict(otd_states),
                        "total_cups": total_cups,
                        "status": final_status,
                    }
                    if error_msg:
                        result_payload["error"] = error_msg
                    with self._lock:
                        finished = dict(order_record)
                        finished["otd_states"] = dict(otd_states)
                        finished["status"] = final_status
                        finished["finished_at"] = time.time()
                        if error_msg:
                            finished["error"] = error_msg
                        self._last_order = finished
                        self._active_order = None
                        self._order_in_progress = False
                        if self._order_thread is threading.current_thread():
                            self._order_thread = None
                    self._emit_completion(action_id, final_status, result_payload)

            order_thread = threading.Thread(target=worker, daemon=True, name=f"coffee_{action_id}")
            with self._lock:
                self._order_thread = order_thread
            order_thread.start()
            return {
                "state": "running",
                "action_id": admitted,
                "expected_duration_s": timeout_s,
                "order_code": order.get("orderCode"),
                "order_uuid": order.get("orderUUID"),
                "otd_uuids": otd_uuids,
                "item_count": len(resolved_items),
                "total_cups": total_cups,
                "order": order,
            }
        except Exception:
            if action_id is not None:
                self._completion_gate.close(action_id)
            with self._lock:
                self._active_order = None
                self._order_in_progress = False
            raise

    def _start_try_make(self, args: dict[str, Any]) -> dict[str, Any]:
        if args.get("incafe_make_config_id") is None:
            raise ValueError("incafe_make_config_id is required")
        cfg_id = int(args["incafe_make_config_id"])
        if cfg_id < 1:
            raise ValueError("incafe_make_config_id must be a positive integer >= 1")
        corp_uuid = args.get("corp_uuid")
        eq_id = int(args["equipment_id"]) if args.get("equipment_id") is not None else None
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
                        if self._order_thread is threading.current_thread():
                            self._order_thread = None
                    self._emit_completion(action_id, final_status, result_payload, source="coffee_ops")

            order_thread = threading.Thread(target=worker, daemon=True, name=f"coffee_{action_id}")
            with self._lock:
                self._order_thread = order_thread
            order_thread.start()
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
            raise

    def _require_authenticated_for_start(self, tool_name: str) -> None:
        if not self.client.configured:
            raise ValueError(
                f"{tool_name} requires coffee account and password configured in coffee_state before starting"
            )
        self.client.login(force=False)

    def dispatch(self, action: str, args: dict[str, Any] | None = None) -> dict[str, Any] | None:
        args = dict(args or {})
        tool_name = str(args.get("_tool_name", action)).strip()
        action = str(action or "status").strip().lower()
        if tool_name not in ("coffee_state", "coffee_menu", "coffee_maker", "coffee_ops"):
            return None
        if action == tool_name and tool_name in ("coffee_state", "coffee_menu"):
            action = "info"
        if action == "config":
            if tool_name != "coffee_state":
                raise ValueError(f"action='config' is only supported on coffee_state, not {tool_name}")
            if "base_url" in args and str(args.get("base_url") or "").strip():
                raise ValueError("base_url can only be configured via ARMCAFE_API_BASE_URL environment variable")
            if "price_overrides_json" in args:
                raise ValueError(
                    "price_overrides_json is not a coffee_state setting; "
                    "use coffee_ops.set_price / clear_price (with ops_password) or ARMCAFE_PRICE_OVERRIDES_JSON"
                )
            has_cfg_keys = any(k in args for k in _CONFIG_KEYS)
            if has_cfg_keys:
                if "ops_password" in args:
                    new_ops_pwd = str(args.get("ops_password") or "").strip()
                    if new_ops_pwd:
                        with self._lock:
                            self._ops_password = new_ops_pwd
                summary = self.client.reconfigure(
                    account=args.get("account"),
                    password=args.get("password"),
                    corp_uuid=args.get("corp_uuid"),
                    wxmini_admin_token=args.get("wxmini_admin_token"),
                    equipment_id=args.get("equipment_id"),
                    lang=args.get("lang"),
                )
                if any(args.get(key) for key in ("account", "password", "corp_uuid", "equipment_id", "lang")):
                    with self._lock:
                        self._off_sale_refresh_at = 0.0
                        self._last_full_menu = []
                        self._last_menu = []
                        self._last_menu_success = None
                    self._menu_changed()
            else:
                summary = self.client.config_summary()
            return {"state": "configured", "coffee": summary}
        if action == "start":
            if "base_url" in args and str(args.get("base_url") or "").strip():
                raise ValueError("base_url can only be configured via ARMCAFE_API_BASE_URL environment variable")
            forbidden = [k for k in _START_FORBIDDEN_CONFIG_KEYS if k in args]
            if forbidden:
                raise ValueError(
                    f"configuration keys {forbidden} cannot be passed to action='start'; use coffee_state config"
                )

        if tool_name == "coffee_state":
            if action == "info":
                with self._lock:
                    is_active = "coffee_state" in self._active_tools
                return {
                    "state": "running" if is_active else "idle",
                    "tool": "coffee_state",
                    "configured": self.client.configured,
                    "config": self.client.config_summary(),
                    "topics": self._topics["coffee_state"],
                }
            if action == "start":
                self._require_authenticated_for_start("coffee_state")
                with self._lock:
                    self._active_tools.add("coffee_state")
                self._ensure_state_poller_started()
                snap = self._refresh_state()
                return {"state": "running", **snap}
            if action == "stop":
                with self._lock:
                    self._active_tools.discard("coffee_state")
                self._stop_state_poller()
                return {"state": "idle"}
            if action == "status":
                snap = self._refresh_state()
                return {"state": "ok", **snap}
            raise ValueError(f"unsupported coffee_state action: {action}")

        if tool_name == "coffee_menu":
            if action == "info":
                with self._lock:
                    is_active = "coffee_menu" in self._active_tools
                return {
                    "state": "running" if is_active else "idle",
                    "tool": "coffee_menu",
                    "configured": self.client.configured,
                    "config": self.client.config_summary(),
                    "topics": self._topics["coffee_menu"],
                }
            if action == "start":
                self._require_authenticated_for_start("coffee_menu")
                with self._lock:
                    self._active_tools.add("coffee_menu")
                self._ensure_menu_poller_started()
                snap = self._refresh_menu()
                return {"state": "running", **snap}
            if action == "stop":
                with self._lock:
                    self._active_tools.discard("coffee_menu")
                self._stop_menu_poller()
                return {"state": "idle"}
            if action == "status":
                eq_id = int(args["equipment_id"]) if args.get("equipment_id") is not None else None
                state = args.get("state")
                if state not in (None, "", 2, "2"):
                    raise ValueError("coffee_menu.status only supports Available; use coffee_maker.menu for other filters")
                snap = self._refresh_menu(corp_uuid=args.get("corp_uuid"), equipment_id=eq_id)
                return {"state": "ok", **snap}
            raise ValueError(f"unsupported coffee_menu action: {action}")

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
                }
            if action == "start":
                self._require_authenticated_for_start("coffee_maker")
                if not self._menu_poller_running:
                    self._refresh_menu()
                with self._lock:
                    self._active_tools.add("coffee_maker")
                return {"state": "ready", "configured": self.client.configured}
            if action == "stop":
                with self._lock:
                    self._active_tools.discard("coffee_maker")
                return {"state": "idle"}
            if action == "equipments":
                items = self.client.query_equipments(
                    corp_uuid=args.get("corp_uuid"),
                    include_sub_corp=int(args.get("include_sub_corp", 0) or 0),
                    page_num=int(args.get("page_num", 1) or 1),
                    page_size=int(args.get("page_size", 20) or 20),
                )
                return {"state": "ok", "count": len(items), "equipments": items}
            if action == "menu":
                eq_id = int(args["equipment_id"]) if args.get("equipment_id") is not None else None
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
                    eq_id = int(args["equipment_id"]) if args.get("equipment_id") is not None else None
                    otd = self.client.query_otd_status(
                        str(otd_uuid),
                        corp_uuid=args.get("corp_uuid"),
                        equipment_id=eq_id,
                    )
                    return {"state": "ok", "otd_uuid": str(otd_uuid), "otd": otd}
                return {"state": "ok", **self._state_payload()}
            if action in ("make", "make_latte_art", "make_batch"):
                return self._start_make({**args, "action": action})
            raise ValueError(f"unsupported coffee_maker action: {action}")

        if tool_name == "coffee_ops":
            return dispatch_ops(self, action, args)

        raise ValueError(f"unknown tool: {tool_name}")

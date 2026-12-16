"""ArmCafe cloud coffee machine plugin (coffee_state, coffee_menu, coffee_maker)."""

from __future__ import annotations

import json
import threading
import time
import uuid
from typing import Any, Callable

from common.vendor_runtime import action_schema, tool

if __package__:
    from .coffee_client import BUSY_STATUS_DESCRIPTIONS, CoffeeApiClient, CoffeeApiError
    from .completion import AcpNotifier
else:
    from coffee_client import BUSY_STATUS_DESCRIPTIONS, CoffeeApiClient, CoffeeApiError
    from completion import AcpNotifier

TERMINAL_FAILURE_STATES = {"FAIL", "FAILED", "ERROR", "CANCEL", "CANCELED", "CANCELLED", "ABORTED"}


class CoffeeBusyError(RuntimeError):
    """Raised when coffee_maker already has an order in progress."""


class CoffeePlugin:
    """Provides coffee_state (sensor), coffee_menu (sensor), and coffee_maker (actuator)."""

    PREFIX = "coffee"

    def __init__(
        self,
        config: dict[str, Any],
        namespace: str = "elite_armcafe",
        ros2: Any = None,
        *,
        client: CoffeeApiClient | None = None,
        notify: Callable[[str, str, dict[str, Any]], None] | None = None,
    ):
        self.config = config or {}
        cfg = self.config.get("coffee", {})
        self.client = client if client is not None else CoffeeApiClient(self.config)
        self._ros2 = ros2
        self._namespace = namespace.strip("/") or "elite_armcafe"

        self._poll_interval_s = max(0.5, float(cfg.get("poll_interval_s", 3.0) or 3.0))
        self._menu_poll_interval_s = max(0.5, float(cfg.get("menu_poll_interval_s", 30.0) or 30.0))
        self._order_poll_interval_s = max(0.02, float(cfg.get("order_poll_interval_s", 2.0) or 2.0))
        self._order_timeout_s = max(10.0, float(cfg.get("order_timeout_s", 600.0) or 600.0))
        self._max_cups_per_order = max(1, min(10, int(cfg.get("max_cups_per_order", 10) or 10)))

        self.notifier = AcpNotifier("coffee_maker", notify=notify)

        self._lock = threading.RLock()
        self._active_tools: set[str] = set()
        self._state_poller_running = False
        self._menu_poller_running = False
        self._state_stop_event = threading.Event()
        self._menu_stop_event = threading.Event()
        # Separate event for active cloud-order workers so card-level stop() never drops
        # an already submitted cloud order or its in-progress lock.
        self._order_shutdown_event = threading.Event()
        self._state_poll_thread: threading.Thread | None = None
        self._menu_poll_thread: threading.Thread | None = None
        self._order_thread: threading.Thread | None = None
        self._node = None
        self._state_publisher = None
        self._menu_publisher = None
        self._msg_type = None

        self._last_busy: dict[str, Any] = {
            "status": 200,
            "status_label": BUSY_STATUS_DESCRIPTIONS.get(200, "idle"),
            "busy": False,
            "idle": True,
            "online": False,
            "message": "not polled yet",
        }
        self._last_menu: list[dict[str, Any]] = []
        self._last_menu_state_filter: int = 1
        self._last_menu_error: str | None = None
        self._order_in_progress = False
        self._active_order: dict[str, Any] | None = None
        self._last_order: dict[str, Any] | None = None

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
    def _shared_config_schema() -> dict[str, Any]:
        return {
            "type": "object",
            "properties": {
                "base_url": {
                    "type": "string",
                    "default": "https://coffee.qarmbot.cn/api",
                    "description": "千臂智能咖啡机云端 API 基地址（配置后由 coffee_state / coffee_menu / coffee_maker 共用）",
                    "scope": "shared",
                    "x-sensitive": True,
                },
                "account": {
                    "type": "string",
                    "description": "ArmCafe 平台登录账号（在 coffee_state 填写一次即可，三张咖啡机卡片共用）",
                    "scope": "shared",
                    "x-sensitive": True,
                },
                "password": {
                    "type": "string",
                    "format": "password",
                    "description": "ArmCafe 平台登录密码（在 coffee_state 填写一次即可，三张咖啡机卡片共用）",
                    "scope": "shared",
                    "x-sensitive": True,
                },
                "corp_uuid": {
                    "type": "string",
                    "description": "企业 corpUUID（留空时从登录结果自动获取）",
                    "scope": "shared",
                    "x-sensitive": True,
                },
                "equipment_id": {
                    "type": "integer",
                    "minimum": 1,
                    "description": "默认目标咖啡机设备 ID（正整数 >= 1；账号仅绑定单台设备时留空可自动发现）",
                    "scope": "shared",
                },
                "lang": {
                    "type": "string",
                    "enum": ["zh_cn", "en_us"],
                    "default": "zh_cn",
                    "description": "接口语言，可选 zh_cn 或 en_us（默认 zh_cn）",
                    "scope": "shared",
                },
            },
            "required": ["account", "password"],
        }

    def get_tools(self) -> list[dict[str, Any]]:
        # Only coffee_state exposes configSchema so users maintain a single credential
        # form in the UI instead of three unsynced per-card forms; coffee_menu and
        # coffee_maker reuse the same backend CoffeeApiClient.
        coffee_state_tool = tool(
            "coffee_state",
            "sensor",
            "千臂智能咖啡机在线状态、忙碌状态码（isBusy）与当前制作订单摘要（全局账密配置入口）",
            topic_out=self._topics["coffee_state"],
        )
        coffee_state_tool["configSchema"] = self._shared_config_schema()

        coffee_menu_tool = tool(
            "coffee_menu",
            "sensor",
            "千臂智能咖啡机常驻饮品菜单传感器（定期同步在售饮品 makeConfigId、mcUUID、名称与价格；复用 coffee_state 鉴权配置）",
            topic_out=self._topics["coffee_menu"],
        )

        maker_schema = action_schema(
            {
                "info": ([], "查看千臂智能咖啡机控制卡说明与当前配置摘要"),
                "start": ([], "校验咖啡机鉴权并激活下单控制卡（复用 coffee_state 鉴权配置）"),
                "stop": ([], "停用下单控制卡（不中断云端已提交的制作订单）"),
                "status": ([], "查询当前/最近订单缓存状态，或传入 otd_uuid 查询云端单杯制作进度"),
                "equipments": ([], "查询企业名下咖啡机设备列表"),
                "menu": ([], "实时查询咖啡机在售饮品菜单（含 makeConfigId、mcUUID、名称与价格）"),
                "make": ([], "下单制作单杯或多杯咖啡（支持 items 合并下单或 goods_name/make_config_id 单杯下单，ACP 异步回调完成）"),
            },
            {
                "items": {
                    "type": "array",
                    "minItems": 1,
                    "maxItems": self._max_cups_per_order,
                    "description": (
                        f"多杯合并下单饮品列表，单笔总杯数限位 [1, {self._max_cups_per_order}]；"
                        "每项需包含 goodsName/makeConfigId/mcUUID 之一，以及可选 count（单品杯数 [1, 10]，默认 1）"
                    ),
                    "items": {
                        "type": "object",
                        "properties": {
                            "goodsName": {"type": "string", "description": "饮品名称，需与菜单返回的 goodsName/nameCn/name 匹配"},
                            "makeConfigId": {"type": "integer", "minimum": 1, "description": "饮品配置 ID（正整数 >= 1）"},
                            "mcUUID": {"type": "string", "description": "饮品配置 UUID"},
                            "count": {
                                "type": "integer",
                                "minimum": 1,
                                "maximum": self._max_cups_per_order,
                                "default": 1,
                                "description": f"该饮品杯数，范围 [1, {self._max_cups_per_order}]（默认 1）",
                            },
                        },
                    },
                },
                "goods_name": {
                    "type": "string",
                    "description": "单杯快捷下单饮品名称（非空字符串，需与菜单返回的饮品名称匹配）",
                },
                "make_config_id": {
                    "type": "integer",
                    "minimum": 1,
                    "description": "单杯快捷下单饮品配置 ID（正整数 >= 1）",
                },
                "count": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": self._max_cups_per_order,
                    "default": 1,
                    "description": f"单杯快捷下单时的杯数，限位范围 [1, {self._max_cups_per_order}]（默认 1）",
                },
                "equipment_id": {
                    "type": "integer",
                    "minimum": 1,
                    "description": "目标咖啡机设备 ID（正整数 >= 1，留空使用配置默认值）",
                },
                "corp_uuid": {
                    "type": "string",
                    "description": "企业 corpUUID（留空使用登录态或配置默认值）",
                },
                "lang": {
                    "type": "string",
                    "enum": ["zh_cn", "en_us"],
                    "default": "zh_cn",
                    "description": "下单语言，可选 zh_cn / en_us（默认 zh_cn）",
                },
                "state": {
                    "type": "integer",
                    "enum": [0, 1],
                    "default": 1,
                    "description": "菜单筛选状态：1=在售，0=下架（默认 1）",
                },
                "include_sub_corp": {
                    "type": "integer",
                    "enum": [0, 1],
                    "default": 0,
                    "description": "查询设备列表时是否包含子公司：0=否，1=是（默认 0）",
                },
                "page_num": {
                    "type": "integer",
                    "minimum": 1,
                    "default": 1,
                    "description": "设备列表分页页码，范围 >= 1（默认 1）",
                },
                "page_size": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 100,
                    "default": 20,
                    "description": "设备列表每页条数，限位范围 [1, 100]（默认 20）",
                },
                "otd_uuid": {
                    "type": "string",
                    "description": "查询单杯制作进度时的 otdUUID（非空字符串，留空返回当前/最近订单汇总）",
                },
                "order_timeout_s": {
                    "type": "number",
                    "minimum": 10.0,
                    "maximum": 1800.0,
                    "description": "制作进度轮询超时时间（秒），限位范围 [10, 1800]（默认 600）",
                },
            },
        )
        maker_schema["x-resource"] = ["coffee_machine"]
        maker_schema["x-completion"] = {"actions": ["make"]}
        coffee_maker_tool = tool(
            "coffee_maker",
            "actuator",
            "千臂智能咖啡机设备查询、饮品菜单查询与单/多杯合并下单制作控制（复用 coffee_state 鉴权配置）",
            schema=maker_schema,
        )
        return [coffee_state_tool, coffee_menu_tool, coffee_maker_tool]

    def _ensure_ros_publishers(self) -> None:
        if self._ros2 is None or self._node is not None:
            return
        try:
            from rclpy.node import Node
            from std_msgs.msg import String

            ctx = getattr(self._ros2, "ctx_core", None) or self._ros2.ctx_robot
            executor = getattr(self._ros2, "executor_core", None) or self._ros2.executor_robot
            self._node = Node("elite_armcafe_coffee", context=ctx)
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
            self._state_stop_event.clear()
            self._ensure_ros_publishers()
            self._state_poll_thread = threading.Thread(
                target=self._state_poll_loop,
                daemon=True,
                name="elite_coffee_state",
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
            self._menu_stop_event.clear()
            self._ensure_ros_publishers()
            self._menu_poll_thread = threading.Thread(
                target=self._menu_poll_loop,
                daemon=True,
                name="elite_coffee_menu",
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
        if not self.client.configured:
            return
        with self._lock:
            self._active_tools.update(("coffee_state", "coffee_menu", "coffee_maker"))
        self._ensure_state_poller_started()
        self._ensure_menu_poller_started()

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
        self.notifier.response_sent(action_id)

    def _state_poll_loop(self) -> None:
        while not self._state_stop_event.is_set():
            if self.client.configured:
                try:
                    self._refresh_state()
                except Exception:
                    pass
            self._state_stop_event.wait(self._poll_interval_s)

    def _menu_poll_loop(self) -> None:
        while not self._menu_stop_event.is_set():
            if self.client.configured:
                try:
                    self._refresh_menu()
                except Exception:
                    pass
            self._menu_stop_event.wait(self._menu_poll_interval_s)

    def _publish_json(self, publisher: Any, payload: dict[str, Any]) -> None:
        if publisher is None or self._msg_type is None:
            return
        try:
            msg = self._msg_type()
            msg.data = json.dumps(payload, ensure_ascii=False)
            publisher.publish(msg)
        except Exception:
            pass

    def _state_payload(self) -> dict[str, Any]:
        with self._lock:
            return {
                "timestamp": time.time(),
                "configured": self.client.configured,
                "machine": dict(self._last_busy),
                "active_order": dict(self._active_order) if self._active_order else None,
                "last_order": dict(self._last_order) if self._last_order else None,
            }

    def _menu_payload(self) -> dict[str, Any]:
        with self._lock:
            payload: dict[str, Any] = {
                "timestamp": time.time(),
                "configured": self.client.configured,
                "state_filter": self._last_menu_state_filter,
                "count": len(self._last_menu),
                "menu": list(self._last_menu),
            }
            if self._last_menu_error:
                payload["error"] = self._last_menu_error
            return payload

    def _refresh_state(
        self,
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
    ) -> dict[str, Any]:
        if self.client.configured:
            try:
                busy = self.client.is_busy(corp_uuid=corp_uuid, equipment_id=equipment_id)
                with self._lock:
                    self._last_busy = busy
            except Exception as exc:
                with self._lock:
                    self._last_busy = self._unknown_busy_state(exc)
        payload = self._state_payload()
        self._publish_json(self._state_publisher, payload)
        return payload

    def _refresh_menu(
        self,
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
        state: int = 1,
    ) -> dict[str, Any]:
        if self.client.configured:
            try:
                items = self.client.query_menu(
                    corp_uuid=corp_uuid,
                    equipment_id=equipment_id,
                    state=int(state),
                )
                with self._lock:
                    self._last_menu = list(items)
                    self._last_menu_state_filter = int(state)
                    self._last_menu_error = None
            except Exception as exc:
                with self._lock:
                    self._last_menu_error = self._format_cloud_error(exc)
        payload = self._menu_payload()
        self._publish_json(self._menu_publisher, payload)
        return payload

    def _resolve_order_items(
        self,
        args: dict[str, Any],
        *,
        corp_uuid: str | None = None,
        equipment_id: int | None = None,
    ) -> tuple[list[dict[str, Any]], int]:
        raw_items = args.get("items")
        if raw_items is None:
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

        # Fetch menu to resolve missing makeConfigId / mcUUID / price / goodsName.
        # Live API items use id / nameCn / name, while doc examples use makeConfigId / goodsName.
        menu = self.client.query_menu(corp_uuid=corp_uuid, equipment_id=equipment_id, state=1)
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
            price = float(entry.get("price", matched.get("price", 0.0)))
            resolved.append(
                {
                    "makeConfigId": int(matched_id),
                    "mcUUID": str(matched.get("mcUUID", "")),
                    "goodsName": str(matched_name),
                    "count": cnt,
                    "price": price,
                    "sum": round(price * cnt, 2),
                }
            )
        return resolved, total_cups

    def _start_make(self, args: dict[str, Any]) -> dict[str, Any]:
        corp_uuid = args.get("corp_uuid")
        equipment_id = int(args["equipment_id"]) if args.get("equipment_id") is not None else None
        lang = args.get("lang")
        timeout_s = float(args.get("order_timeout_s", self._order_timeout_s) or self._order_timeout_s)
        if timeout_s < 10.0 or timeout_s > 1800.0:
            raise ValueError("order_timeout_s must be within [10, 1800]")

        with self._lock:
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
            admitted = self.notifier.admit(action_id)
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
                final_status = "completed"
                error_msg = ""
                otd_states = dict(order_record["otd_states"])
                try:
                    if otd_uuids:
                        while not self._order_shutdown_event.is_set():
                            all_done = True
                            failed_uid = None
                            for uid in otd_uuids:
                                if otd_states[uid] == "SUCCESS":
                                    continue
                                res = self.client.query_otd_status(
                                    uid,
                                    corp_uuid=corp_uuid,
                                    equipment_id=equipment_id,
                                )
                                st = str(res.get("makeState") or res.get("state") or "WAIT_MAKE").upper()
                                otd_states[uid] = st
                                if st in TERMINAL_FAILURE_STATES:
                                    failed_uid = (uid, st)
                                    break
                                if st != "SUCCESS":
                                    all_done = False
                            with self._lock:
                                if self._active_order is not None:
                                    self._active_order["otd_states"] = dict(otd_states)
                            if failed_uid is not None:
                                final_status = "failed"
                                error_msg = f"cup {failed_uid[0]} entered terminal state {failed_uid[1]}"
                                break
                            if all_done:
                                final_status = "completed"
                                break
                            if time.time() >= deadline:
                                final_status = "failed"
                                error_msg = f"order polling timed out after {timeout_s:g}s"
                                break
                            self._order_shutdown_event.wait(self._order_poll_interval_s)
                        else:
                            final_status = "cancelled"
                            error_msg = "driver shut down during coffee polling"
                except Exception as exc:
                    final_status = "failed"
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
                    self.notifier.emit(action_id, final_status, result_payload)

            order_thread = threading.Thread(target=worker, daemon=True, name=f"coffee_{action_id}")
            with self._lock:
                self._order_shutdown_event.clear()
                self._order_thread = order_thread
            order_thread.start()
            return {
                "state": "running",
                "action_id": admitted,
                "order_code": order.get("orderCode"),
                "order_uuid": order.get("orderUUID"),
                "otd_uuids": otd_uuids,
                "item_count": len(resolved_items),
                "total_cups": total_cups,
                "order": order,
            }
        except Exception:
            if action_id is not None:
                self.notifier.cancel_gate(action_id)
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
        if tool_name not in ("coffee_state", "coffee_menu", "coffee_maker"):
            return None
        if action in ("config", "start") and any(
            k in args for k in ("base_url", "account", "password", "corp_uuid", "equipment_id", "lang")
        ):
            summary = self.client.reconfigure(
                base_url=args.get("base_url"),
                account=args.get("account"),
                password=args.get("password"),
                corp_uuid=args.get("corp_uuid"),
                equipment_id=args.get("equipment_id"),
                lang=args.get("lang"),
            )
            if action == "config":
                return {"state": "configured", "coffee": summary}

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
                state_filter = int(args.get("state", 1) if args.get("state") is not None else 1)
                snap = self._refresh_menu(
                    corp_uuid=args.get("corp_uuid"),
                    equipment_id=eq_id,
                    state=state_filter,
                )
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
                state_filter = int(args.get("state", 1) if args.get("state") is not None else 1)
                menu = self.client.query_menu(
                    corp_uuid=args.get("corp_uuid"),
                    equipment_id=eq_id,
                    state=state_filter,
                )
                with self._lock:
                    self._last_menu = list(menu)
                    self._last_menu_state_filter = state_filter
                    self._last_menu_error = None
                return {"state": "ok", "count": len(menu), "menu": menu}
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
            if action == "make":
                return self._start_make(args)
            raise ValueError(f"unsupported coffee_maker action: {action}")

        raise ValueError(f"unknown tool: {tool_name}")

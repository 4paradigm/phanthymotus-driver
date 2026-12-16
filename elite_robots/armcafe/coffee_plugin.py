"""ArmCafe cloud coffee machine plugin (coffee_state, coffee_menu, coffee_maker, coffee_ops)."""

from __future__ import annotations

import json
import math
import os
import threading
import time
import uuid
from typing import Any, Callable

from common.snapshot_archive import AdmittedAction, CompletionGate, acp_notify
from common.vendor_runtime import action_schema, tool

if __package__:
    from .coffee_client import (
        BUSY_STATUS_DESCRIPTIONS,
        ORDER_OPERATIONS,
        SIMPLE_DEVICE_OPERATIONS,
        CoffeeApiClient,
        CoffeeApiError,
    )
else:
    from coffee_client import (
        BUSY_STATUS_DESCRIPTIONS,
        ORDER_OPERATIONS,
        SIMPLE_DEVICE_OPERATIONS,
        CoffeeApiClient,
        CoffeeApiError,
    )

TERMINAL_FAILURE_STATES = {"FAIL", "FAILED", "ERROR", "CANCEL", "CANCELED", "CANCELLED", "ABORTED"}
_CONFIG_KEYS = (
    "base_url",
    "account",
    "password",
    "corp_uuid",
    "wxmini_admin_token",
    "equipment_id",
    "lang",
    "price_password",
)


class CoffeeBusyError(RuntimeError):
    """Raised when coffee_maker already has an order in progress."""


class CoffeePlugin:
    """Provides coffee_state (sensor), coffee_menu (sensor), coffee_maker (actuator), and coffee_ops (actuator)."""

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
        self._order_poll_interval_s = max(1.0, float(cfg.get("order_poll_interval_s", 2.0) or 2.0))
        self._order_timeout_s = max(10.0, float(cfg.get("order_timeout_s", 600.0) or 600.0))
        self._max_cups_per_order = max(1, min(10, int(cfg.get("max_cups_per_order", 10) or 10)))
        raw_price_pwd = os.environ.get("ARMCAFE_PRICE_PASSWORD")
        if raw_price_pwd is None or not str(raw_price_pwd).strip():
            raw_price_pwd = cfg.get("price_password", "")
        self._price_password = str(raw_price_pwd or "").strip()

        self._notify = notify
        self._completion_gate = CompletionGate()
        self._last_state_log_err: str | None = None
        self._last_menu_log_err: str | None = None
        self._last_publish_log_err: str | None = None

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
            "status": 0,
            "status_label": "unknown",
            "busy": False,
            "idle": False,
            "online": False,
            "unknown": True,
            "message": "not polled yet",
        }
        self._last_menu: list[dict[str, Any]] = []
        self._last_menu_state_filter: int = 1
        self._last_menu_error: str | None = None
        self._order_in_progress = False
        self._active_order: dict[str, Any] | None = None
        self._last_order: dict[str, Any] | None = None
        self._price_overrides_by_id: dict[int, float] = {}
        self._price_overrides_by_name: dict[str, float] = {}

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
                    "description": "千臂智能咖啡机云端 API 基地址（配置后由 coffee_state / coffee_menu / coffee_maker / coffee_ops 四张卡片共用）",
                    "scope": "shared",
                    "x-sensitive": True,
                },
                "account": {
                    "type": "string",
                    "description": "ArmCafe 平台登录账号（在 coffee_state 填写一次即可，四张咖啡机卡片共用）",
                    "scope": "shared",
                    "x-sensitive": True,
                },
                "password": {
                    "type": "string",
                    "format": "password",
                    "description": "ArmCafe 平台登录密码（在 coffee_state 填写一次即可，四张咖啡机卡片共用）",
                    "scope": "shared",
                    "x-sensitive": True,
                },
                "corp_uuid": {
                    "type": "string",
                    "description": "企业 corpUUID（留空时从登录结果自动获取）",
                    "scope": "shared",
                    "x-sensitive": True,
                },
                "wxmini_admin_token": {
                    "type": "string",
                    "format": "password",
                    "description": "管理端上传接口所需的 wxminiAdminToken（可选；留空时上传拉花图会自动尝试普通登录态与回退接口）",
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
                "price_password": {
                    "type": "string",
                    "format": "password",
                    "description": "运维卡 coffee_ops 设置/清除饮品单价覆盖（set_price / clear_price）时所需的操作密码（无默认值，未配置时拒绝改价）",
                    "scope": "shared",
                    "x-sensitive": True,
                },
            },
            "required": ["account", "password"],
        }

    def _cached_menu_dropdown_options(self) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
        """Build oneOf dropdown options strictly from in-memory _last_menu (zero network I/O)."""
        with self._lock:
            menu_snapshot = list(self._last_menu)
        name_options: list[dict[str, Any]] = []
        id_options: list[dict[str, Any]] = []
        seen_names: set[str] = set()
        seen_ids: set[int] = set()
        for item in menu_snapshot:
            if not isinstance(item, dict):
                continue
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
            price = item.get("price")
            meta_parts: list[str] = []
            if mid is not None:
                meta_parts.append(f"ID:{mid}")
            if price is not None:
                meta_parts.append(f"¥{price}")
            title = f"{name} ({', '.join(meta_parts)})" if (name and meta_parts) else (name or f"ID:{mid}")
            if name and name not in seen_names:
                seen_names.add(name)
                name_options.append({"const": name, "title": title})
            if mid is not None and mid not in seen_ids:
                seen_ids.add(mid)
                id_options.append({"const": mid, "title": title})
        return name_options, id_options

    def get_tools(self) -> list[dict[str, Any]]:
        # Only coffee_state exposes configSchema so users maintain a single credential
        # form in the UI instead of four unsynced per-card forms; coffee_menu,
        # coffee_maker, and coffee_ops reuse the same backend CoffeeApiClient.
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

        name_options, id_options = self._cached_menu_dropdown_options()

        goods_name_prop: dict[str, Any] = {
            "type": "string",
            "description": "单杯快捷下单饮品名称（非空字符串，需与菜单返回的饮品名称匹配；菜单同步后自动提供实时下拉选项）",
        }
        if name_options:
            goods_name_prop["oneOf"] = name_options

        make_config_id_prop: dict[str, Any] = {
            "type": "integer",
            "minimum": 1,
            "description": "单杯快捷下单饮品配置 ID（正整数 >= 1；菜单同步后自动提供实时下拉选项）",
        }
        if id_options:
            make_config_id_prop["oneOf"] = id_options

        maker_schema = action_schema(
            {
                "info": ([], "查看千臂智能咖啡机控制卡说明与当前配置摘要"),
                "start": ([], "校验咖啡机鉴权并激活下单控制卡（复用 coffee_state 鉴权配置）"),
                "stop": ([], "停用下单控制卡（不中断云端已提交的制作订单）"),
                "status": (["otd_uuid", "equipment_id", "corp_uuid"], "查询当前/最近订单缓存状态，或传入 otd_uuid 查询云端单杯制作进度"),
                "equipments": (["corp_uuid", "include_sub_corp", "page_num", "page_size"], "查询企业名下咖啡机设备列表"),
                "menu": (["equipment_id", "corp_uuid", "state"], "实时查询咖啡机在售饮品菜单（含 makeConfigId、mcUUID、名称与价格）"),
                "make": (
                    [
                        "goods_name",
                        "make_config_id",
                        "count",
                        "items",
                        "flower",
                        "print_image_path",
                        "print_image_base64",
                        "print_image_filename",
                        "equipment_id",
                        "corp_uuid",
                        "lang",
                        "order_timeout_s",
                    ],
                    "下单制作单杯或多杯咖啡（支持实时菜单下拉选择、items 合并下单、艺术拉花图 URL/上传与 ACP 异步回调完成）",
                ),
            },
            {
                "items": {
                    "type": "array",
                    "minItems": 1,
                    "maxItems": self._max_cups_per_order,
                    "description": (
                        f"多杯合并下单饮品列表，单笔总杯数限位 [1, {self._max_cups_per_order}]；"
                        "每项需包含 goodsName/makeConfigId/mcUUID 之一，可选 count（单品杯数 [1, 10]，默认 1）及拉花参数 flower/print_image_path/print_image_base64"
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
                            "flower": {
                                "type": "string",
                                "description": "该杯艺术打印/拉花图片 URL（可选，非空 http/https 地址）",
                            },
                            "print_image_path": {
                                "type": "string",
                                "description": "该杯本地拉花图片路径（可选，JPEG/PNG，大小限位 < 2MB，自动上传换取 flower URL）",
                            },
                            "print_image_base64": {
                                "type": "string",
                                "description": "该杯 Base64 拉花图片数据（可选，JPEG/PNG，解码后大小限位 < 2MB，自动上传换取 flower URL）",
                            },
                            "print_image_filename": {
                                "type": "string",
                                "description": "上传该杯拉花图片时的可选文件名（如 latte.png）",
                            },
                        },
                    },
                },
                "goods_name": goods_name_prop,
                "make_config_id": make_config_id_prop,
                "count": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": self._max_cups_per_order,
                    "default": 1,
                    "description": f"单杯快捷下单时的杯数，限位范围 [1, {self._max_cups_per_order}]（默认 1）",
                },
                "flower": {
                    "type": "string",
                    "description": "艺术打印/拉花图片 URL（可选，非空 http/https 地址；直接透传到下单 item.flower）",
                },
                "print_image_path": {
                    "type": "string",
                    "description": "本地艺术打印/拉花图片路径（可选，仅支持 JPEG/PNG，文件大小限位 < 2MB，下单前自动上传换取 flower URL）",
                },
                "print_image_base64": {
                    "type": "string",
                    "description": "Base64 编码的艺术打印/拉花图片数据（可选，支持 data URI，仅支持 JPEG/PNG，解码后限位 < 2MB，下单前自动上传换取 flower URL）",
                },
                "print_image_filename": {
                    "type": "string",
                    "description": "上传拉花图片时的可选文件名（长度限位 1~128，例如 latte.png）",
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
                    "maximum": float(self._order_timeout_s),
                    "description": f"制作进度轮询超时时间（秒），限位范围 [10, {int(self._order_timeout_s)}]（默认 {int(self._order_timeout_s)}，不得超过驱动配置上限）",
                },
            },
        )
        maker_schema["x-resource"] = ["coffee_machine"]
        maker_schema["x-completion"] = {"actions": ["make"], "timeout": int(self._order_timeout_s) + 30}
        coffee_maker_tool = tool(
            "coffee_maker",
            "actuator",
            "千臂智能咖啡机设备查询、饮品菜单查询与单/多杯合并下单制作控制（支持实时菜单下拉与艺术拉花上传；复用 coffee_state 鉴权配置）",
            schema=maker_schema,
        )

        try_make_config_prop: dict[str, Any] = {
            "type": "integer",
            "minimum": 1,
            "description": "后台试做饮品配置 ID（正整数 >= 1；菜单同步后自动提供实时下拉选项）",
        }
        if id_options:
            try_make_config_prop["oneOf"] = id_options

        ops_make_config_id_prop: dict[str, Any] = {
            "type": "integer",
            "minimum": 1,
            "description": "目标饮品配置 ID（正整数 >= 1；用于 set_price/clear_price，菜单同步后自动提供实时下拉选项）",
        }
        if id_options:
            ops_make_config_id_prop["oneOf"] = id_options

        ops_goods_name_prop: dict[str, Any] = {
            "type": "string",
            "description": "目标饮品名称（非空字符串；用于 set_price/clear_price，菜单同步后自动提供实时下拉选项）",
        }
        if name_options:
            ops_goods_name_prop["oneOf"] = name_options

        ops_schema = action_schema(
            {
                "info": ([], "查看千臂智能咖啡机运维控制卡说明与当前配置摘要"),
                "start": ([], "校验咖啡机鉴权并激活运维控制卡（复用 coffee_state 鉴权配置）"),
                "stop": ([], "停用运维控制卡"),
                "device_detail": (["equipment_id"], "查询设备详情（序列号、型号、所属组织与配置信息）"),
                "device_status": (["equipment_id"], "查询设备实时运行状态（状态码 1~8 映射）"),
                "door_status": (["equipment_id"], "查询设备单元门/取杯门当前开关状态"),
                "operate": (["operation", "equipment_id"], "执行设备运维指令（开启/关闭运营、上下电、机械臂复位、故障恢复、各类清洗与消毒）"),
                "zero_init": (["equipment_id"], "执行设备归零初始化（zeroInit）"),
                "unit_door": (["door_action", "confirm_force_close", "equipment_id"], "控制设备单元门开关（强制关门 close 必须显式传 confirm_force_close=true）"),
                "pump_clean": (["pumps", "equipment_id"], "按泵配置列表执行泵管路清洗"),
                "set_welcome": (["is_welcome", "project", "make_delay", "welcome_delay", "equipment_id"], "配置设备迎宾开关、迎宾项目与制作/迎宾延迟时间"),
                "try_make": (
                    [
                        "incafe_make_config_id",
                        "name",
                        "size",
                        "bean_type",
                        "flower",
                        "print_image_path",
                        "print_image_base64",
                        "print_image_filename",
                        "order_timeout_s",
                        "equipment_id",
                        "corp_uuid",
                    ],
                    "后台运维试做单杯饮品（支持附带拉花图片 URL 或本地/Base64 上传；异步轮询至设备空闲后经 ACP 上报完成）",
                ),
                "materials_list": (["equipment_id", "corp_uuid"], "查询设备物料列表与当前余量、告警阈值、停机阈值"),
                "material_update_remain": (
                    ["material_id", "remain", "alert_threshold", "total", "stop_threshold", "count_way", "equipment_id", "corp_uuid"],
                    "更新指定物料余量、告警阈值、总量与停机阈值（count_way=20 时不提交 stopThreshold）",
                ),
                "material_init": (["equipment_id"], "初始化设备默认物料配置"),
                "material_delete": (["material_id"], "删除指定物料记录"),
                "material_save": (["material_payload"], "新增或保存物料配置对象"),
                "orders_list": (["page_num", "page_size", "filters", "equipment_id", "corp_uuid"], "分页查询设备订单记录（支持附加筛选字段）"),
                "order_operate": (["order_operation", "otd_uuid", "corp_uuid"], "对指定杯次执行暂停、取消暂停、忽略、取消忽略或重做"),
                "order_update_memo": (["otd_uuid", "memo", "corp_uuid"], "更新指定杯次订单运维备注"),
                "order_refund": (["order_uuid", "otd_uuid", "refund_type", "corp_uuid"], "对指定订单/杯次发起退款"),
                "print_image_upload": (["print_image_path", "print_image_base64", "print_image_filename"], "上传艺术拉花打印图片并返回云端 URL（仅 JPEG/PNG，< 2MB）"),
                "print_images_list": (
                    ["page_num", "page_size", "device_sn", "status", "start_time", "end_time", "equipment_id", "corp_uuid"],
                    "分页查询设备拉花打印图库列表",
                ),
                "print_images_batch_add": (
                    ["images", "device_sn", "org_id", "sort", "status", "equipment_id", "corp_uuid"],
                    "批量将云端图片 URL 绑定到设备拉花打印图库",
                ),
                "print_image_enable": (["image_id"], "启用指定拉花打印图片"),
                "print_image_disable": (["image_id"], "禁用指定拉花打印图片"),
                "print_images_copy": (["image_ids", "target_devices"], "将指定拉花打印图片复制到目标设备列表"),
                "print_image_delete": (["image_id"], "删除指定拉花打印图片"),
                "print_images_batch_delete": (["image_ids"], "批量删除指定拉花打印图片"),
                "set_price": (
                    ["make_config_id", "goods_name", "price", "price_password"],
                    "设置饮品驱动侧单价覆盖（需校验 price_password；按 make_config_id 或 goods_name 指定，后续 coffee_maker.make 自动生效）",
                ),
                "clear_price": (
                    ["make_config_id", "goods_name", "clear_all", "price_password"],
                    "清除饮品驱动侧单价覆盖并恢复菜单原价（需校验 price_password；支持按饮品清除或 clear_all=true 全部清除）",
                ),
                "prices_list": ([], "查看当前生效的饮品驱动侧单价覆盖列表"),
            },
            {
                "equipment_id": {
                    "type": "integer",
                    "minimum": 1,
                    "description": "目标咖啡机设备 ID（正整数 >= 1，留空使用配置默认值）",
                },
                "corp_uuid": {
                    "type": "string",
                    "description": "企业 corpUUID（留空使用登录态或配置默认值）",
                },
                "operation": {
                    "type": "string",
                    "enum": sorted(SIMPLE_DEVICE_OPERATIONS),
                    "description": "设备基础运维指令枚举：turnOn/turnOff/poweron/poweroff/armreset/recovery/clean/disinfection/jugclean/jugback/sinkclean/syrupclean",
                },
                "door_action": {
                    "type": "string",
                    "enum": ["open", "close"],
                    "description": "单元门控制动作：open=开门，close=强制关门（需同时传 confirm_force_close=true）",
                },
                "confirm_force_close": {
                    "type": "boolean",
                    "default": False,
                    "description": "强制关门安全确认开关；当 door_action=close 时必须显式传 true 才允许执行",
                },
                "pumps": {
                    "type": "array",
                    "minItems": 1,
                    "description": "泵清洗参数列表（至少 1 项对象，每项包含泵编号及清洗时长等接口要求字段）",
                    "items": {"type": "object"},
                },
                "is_welcome": {
                    "type": "boolean",
                    "description": "是否开启迎宾动作（true=开启，false=关闭）",
                },
                "project": {
                    "type": "string",
                    "default": "",
                    "description": "迎宾动作项目标识（可选字符串，留空表示默认项目）",
                },
                "make_delay": {
                    "type": "integer",
                    "minimum": 0,
                    "maximum": 3600,
                    "default": 0,
                    "description": "制作延迟秒数，限位范围 [0, 3600]（默认 0）",
                },
                "welcome_delay": {
                    "type": "integer",
                    "minimum": 0,
                    "maximum": 3600,
                    "default": 0,
                    "description": "迎宾延迟秒数，限位范围 [0, 3600]（默认 0）",
                },
                "incafe_make_config_id": try_make_config_prop,
                "name": {
                    "type": "string",
                    "default": "",
                    "description": "试做饮品名称（可选字符串）",
                },
                "size": {
                    "type": "string",
                    "default": "",
                    "description": "试做杯型规格（可选字符串，例如中杯/大杯）",
                },
                "bean_type": {
                    "type": "string",
                    "default": "",
                    "description": "试做咖啡豆类型（可选字符串）",
                },
                "flower": {
                    "type": "string",
                    "description": "试做拉花图片 URL（可选，非空 http/https 地址）",
                },
                "print_image_path": {
                    "type": "string",
                    "description": "本地拉花图片文件路径（仅支持 JPEG/PNG，文件大小限位 < 2MB）",
                },
                "print_image_base64": {
                    "type": "string",
                    "description": "Base64 编码拉花图片数据（支持 data URI，仅支持 JPEG/PNG，解码后大小限位 < 2MB）",
                },
                "print_image_filename": {
                    "type": "string",
                    "description": "上传拉花图片时的可选文件名（长度限位 1~128，如 latte.png）",
                },
                "material_id": {
                    "type": "integer",
                    "minimum": 1,
                    "description": "物料记录 ID（正整数 >= 1）",
                },
                "remain": {
                    "type": "number",
                    "minimum": 0,
                    "description": "物料当前余量，限位 >= 0",
                },
                "alert_threshold": {
                    "type": "number",
                    "minimum": 0,
                    "description": "物料低余量告警阈值，限位 >= 0",
                },
                "total": {
                    "type": "number",
                    "minimum": 0,
                    "description": "物料满载总量，限位 >= 0",
                },
                "stop_threshold": {
                    "type": "number",
                    "minimum": 0,
                    "description": "物料停机阈值，限位 >= 0（可选；当 count_way=20 时后端会自动忽略该字段）",
                },
                "count_way": {
                    "type": "integer",
                    "minimum": 0,
                    "description": "物料计量方式代码（可选非负整数；20 表示无需 stopThreshold 的计量方式）",
                },
                "material_payload": {
                    "type": "object",
                    "description": "保存物料时的完整字段对象（非空 JSON 对象，透传至 /inCafe/material/save）",
                },
                "page_num": {
                    "type": "integer",
                    "minimum": 1,
                    "default": 1,
                    "description": "分页页码，范围 >= 1（默认 1）",
                },
                "page_size": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 100,
                    "default": 20,
                    "description": "每页条数，限位范围 [1, 100]（默认 20）",
                },
                "filters": {
                    "type": "object",
                    "description": "订单列表附加筛选条件对象（可选 JSON 对象，例如订单状态、时间区间等）",
                },
                "order_operation": {
                    "type": "string",
                    "enum": sorted(ORDER_OPERATIONS),
                    "description": "订单杯次操作枚举：pause/cancelPause/ignore/cancelIgnore/redo",
                },
                "otd_uuid": {
                    "type": "string",
                    "description": "目标杯次唯一标识 otdUUID（非空字符串）",
                },
                "memo": {
                    "type": "string",
                    "description": "订单运维备注内容（字符串，建议长度 <= 500）",
                },
                "order_uuid": {
                    "type": "string",
                    "description": "目标订单唯一标识 orderUUID（非空字符串，退款时必填）",
                },
                "refund_type": {
                    "type": "string",
                    "default": "ITEM",
                    "description": "退款类型，默认 ITEM（按杯次退款）",
                },
                "device_sn": {
                    "type": "string",
                    "default": "",
                    "description": "设备序列号 SN（可选，留空时后端按设备详情自动补全）",
                },
                "status": {
                    "type": "integer",
                    "enum": [0, 1],
                    "description": "拉花图片启停状态：1=启用，0=禁用（查询时留空表示不筛选，新增时默认 1）",
                },
                "start_time": {
                    "type": "string",
                    "description": "图库查询起始时间（可选，如 YYYY-MM-DD HH:MM:SS）",
                },
                "end_time": {
                    "type": "string",
                    "description": "图库查询结束时间（可选，如 YYYY-MM-DD HH:MM:SS）",
                },
                "images": {
                    "type": "array",
                    "minItems": 1,
                    "description": "待批量入库的云端图片 URL 列表（至少 1 个非空字符串）",
                    "items": {"type": "string"},
                },
                "org_id": {
                    "type": "string",
                    "description": "设备所属组织 ID（可选；留空时由设备详情自动补全）",
                },
                "sort": {
                    "type": "integer",
                    "minimum": 0,
                    "default": 1,
                    "description": "图库排序权重，非负整数 >= 0（默认 1）",
                },
                "image_id": {
                    "type": "integer",
                    "minimum": 1,
                    "description": "拉花图片记录 ID（正整数 >= 1）",
                },
                "image_ids": {
                    "type": "array",
                    "minItems": 1,
                    "description": "拉花图片记录 ID 列表（至少 1 个正整数 >= 1）",
                    "items": {"type": "integer", "minimum": 1},
                },
                "target_devices": {
                    "type": "array",
                    "minItems": 1,
                    "description": "复制图库的目标设备对象列表（至少 1 项，包含目标设备标识字段）",
                    "items": {"type": "object"},
                },
                "make_config_id": ops_make_config_id_prop,
                "goods_name": ops_goods_name_prop,
                "price": {
                    "type": "number",
                    "minimum": 0,
                    "description": "饮品覆盖单价（非负有限数值 >= 0，保留两位小数；仅用于 set_price，需同时传入有效 price_password）",
                },
                "price_password": {
                    "type": "string",
                    "format": "password",
                    "description": "设置或清除饮品单价覆盖（set_price / clear_price）时所需的操作密码",
                },
                "clear_all": {
                    "type": "boolean",
                    "default": False,
                    "description": "是否清除全部驱动侧单价覆盖（仅用于 clear_price；传 true 时清空所有覆盖并恢复菜单原价）",
                },
                "order_timeout_s": {
                    "type": "number",
                    "minimum": 10.0,
                    "maximum": float(self._order_timeout_s),
                    "description": f"后台试做（try_make）轮询设备恢复空闲的超时时间（秒），限位范围 [10, {int(self._order_timeout_s)}]（默认 {int(self._order_timeout_s)}）",
                },
            },
        )
        ops_schema["x-resource"] = ["coffee_machine"]
        ops_schema["x-completion"] = {"actions": ["try_make"], "timeout": int(self._order_timeout_s) + 30}
        coffee_ops_tool = tool(
            "coffee_ops",
            "actuator",
            "千臂智能咖啡机全量云端运维控制卡（设备启停/复位/清洗/门控/迎宾/试做、物料管理、订单运维与退款、拉花图库管理、价格覆盖管理；复用 coffee_state 鉴权配置）",
            schema=ops_schema,
        )
        return [coffee_state_tool, coffee_menu_tool, coffee_maker_tool, coffee_ops_tool]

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
            stop_event = threading.Event()
            self._state_stop_event = stop_event
            self._ensure_ros_publishers()
            self._state_poll_thread = threading.Thread(
                target=self._state_poll_loop,
                args=(stop_event,),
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
            stop_event = threading.Event()
            self._menu_stop_event = stop_event
            self._ensure_ros_publishers()
            self._menu_poll_thread = threading.Thread(
                target=self._menu_poll_loop,
                args=(stop_event,),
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
        acp_notify(
            action_id,
            status,
            result,
            source,
            retries=2,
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
                    self._refresh_state()
                except Exception as exc:
                    self._log_error_transition("_last_state_log_err", "state poll", self._format_cloud_error(exc))
            stop_event.wait(self._poll_interval_s)

    def _menu_poll_loop(self, stop_event: threading.Event) -> None:
        while not stop_event.is_set():
            if self.client.configured:
                try:
                    self._refresh_menu()
                except Exception as exc:
                    self._log_error_transition("_last_menu_log_err", "menu poll", self._format_cloud_error(exc))
            stop_event.wait(self._menu_poll_interval_s)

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
                self._log_error_transition("_last_state_log_err", "state poll", None)
            except Exception as exc:
                err_label = self._format_cloud_error(exc)
                with self._lock:
                    self._last_busy = self._unknown_busy_state(exc)
                self._log_error_transition("_last_state_log_err", "state poll", err_label)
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
                self._log_error_transition("_last_menu_log_err", "menu poll", None)
            except Exception as exc:
                err_label = self._format_cloud_error(exc)
                with self._lock:
                    self._last_menu_error = err_label
                self._log_error_transition("_last_menu_log_err", "menu poll", err_label)
        payload = self._menu_payload()
        self._publish_json(self._menu_publisher, payload)
        return payload

    def _resolve_flower_url(self, source: dict[str, Any], *, default_flower: str = "") -> str:
        flower = str(source.get("flower") or "").strip()
        if flower:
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

    def _check_price_password(self, args: dict[str, Any]) -> None:
        with self._lock:
            expected = self._price_password
        if not expected:
            raise ValueError(
                "未配置改价密码，已拒绝修改单价。请先在 coffee_state 配置 price_password 或通过环境变量 ARMCAFE_PRICE_PASSWORD 设置。"
                "(Price override password is not configured; set price_password in coffee_state or ARMCAFE_PRICE_PASSWORD first.)"
            )
        raw = args.get("price_password")
        pwd = str(raw).strip() if raw is not None else ""
        if not pwd:
            raise ValueError(
                "此操作需要密码。请向操作者索取密码后，在 price_password 参数中传入。"
                "(This operation requires a password. Please ask the operator for the password and provide it via the 'price_password' parameter.)"
            )
        if pwd != expected:
            raise ValueError("密码错误 (Incorrect password)")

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
        return round(val, 2)

    @staticmethod
    def _parse_optional_make_config_id(raw: Any) -> int | None:
        if raw is None:
            return None
        if isinstance(raw, bool):
            raise ValueError("make_config_id must be a positive integer")
        try:
            val = int(raw)
        except (TypeError, ValueError) as exc:
            raise ValueError("make_config_id must be a positive integer") from exc
        if val < 1:
            raise ValueError("make_config_id must be a positive integer")
        return val

    def _price_overrides_snapshot(self) -> dict[str, Any]:
        with self._lock:
            by_id = {str(k): v for k, v in sorted(self._price_overrides_by_id.items())}
            by_name = dict(sorted(self._price_overrides_by_name.items()))
        return {
            "by_id": by_id,
            "by_name": by_name,
            "count": len(by_id) + len(by_name),
        }

    def _resolve_effective_price(self, make_config_id: int, goods_name: str, menu_price: float) -> float:
        with self._lock:
            if make_config_id in self._price_overrides_by_id:
                return self._price_overrides_by_id[make_config_id]
            name_key = goods_name.strip()
            if name_key and name_key in self._price_overrides_by_name:
                return self._price_overrides_by_name[name_key]
        return float(menu_price)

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
        with self._lock:
            self._last_menu = list(menu)
            self._last_menu_state_filter = 1
            self._last_menu_error = None

        default_flower = self._resolve_flower_url(args)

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
            # Ignore any caller-supplied price on coffee_maker.make; pricing is controlled
            # strictly by coffee_ops overrides or the live menu.
            price = self._resolve_effective_price(
                int(matched_id),
                str(matched_name),
                float(matched.get("price", 0.0)),
            )
            resolved_item: dict[str, Any] = {
                "makeConfigId": int(matched_id),
                "mcUUID": str(matched.get("mcUUID", "")),
                "goodsName": str(matched_name),
                "count": cnt,
                "price": price,
                "sum": round(price * cnt, 2),
            }
            flower_url = self._resolve_flower_url(entry, default_flower=default_flower)
            if flower_url:
                resolved_item["flower"] = flower_url
            resolved.append(resolved_item)
        return resolved, total_cups

    def _start_make(self, args: dict[str, Any]) -> dict[str, Any]:
        corp_uuid = args.get("corp_uuid")
        equipment_id = int(args["equipment_id"]) if args.get("equipment_id") is not None else None
        lang = args.get("lang")
        timeout_s = float(args.get("order_timeout_s", self._order_timeout_s) or self._order_timeout_s)
        if timeout_s < 10.0 or timeout_s > self._order_timeout_s:
            raise ValueError(f"order_timeout_s must be within [10, {int(self._order_timeout_s)}]")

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
                    self._emit_completion(action_id, final_status, result_payload)

            order_thread = threading.Thread(target=worker, daemon=True, name=f"coffee_{action_id}")
            with self._lock:
                self._order_shutdown_event.clear()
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

        with self._lock:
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
                    # Wait briefly after dispatching tryMake so the machine has time
                    # to enter busy state before we treat idle(200) as completion.
                    saw_busy = False
                    idle_checks = 0
                    while not self._order_shutdown_event.is_set():
                        self._order_shutdown_event.wait(self._order_poll_interval_s)
                        if self._order_shutdown_event.is_set():
                            final_status = "cancelled"
                            error_msg = "driver shut down during try_make polling"
                            break
                        info = self.client.is_busy(corp_uuid=corp_uuid, equipment_id=eq_id)
                        last_status = info
                        with self._lock:
                            self._last_busy = info
                        code = info.get("status")
                        if code in (411, 412, 413):
                            saw_busy = True
                            idle_checks = 0
                        elif code == 200:
                            idle_checks += 1
                            if saw_busy or idle_checks >= 2:
                                final_status = "completed"
                                break
                        elif code in (401, 414, 415, 500):
                            final_status = "failed"
                            error_msg = f"machine reported status={code} ({info.get('status_label', 'unknown')}) during try_make"
                            break
                        if time.time() >= deadline:
                            final_status = "failed"
                            error_msg = f"try_make polling timed out after {timeout_s:g}s"
                            break
                except Exception as exc:
                    final_status = "failed"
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
                self._order_shutdown_event.clear()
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

    def _dispatch_ops(self, action: str, args: dict[str, Any]) -> dict[str, Any]:
        if action == "info":
            with self._lock:
                is_active = "coffee_ops" in self._active_tools
            return {
                "state": "ready" if is_active else "idle",
                "tool": "coffee_ops",
                "configured": self.client.configured,
                "config": self.client.config_summary(),
                "supported_device_operations": sorted(SIMPLE_DEVICE_OPERATIONS),
                "supported_order_operations": sorted(ORDER_OPERATIONS),
            }
        if action == "start":
            self._require_authenticated_for_start("coffee_ops")
            with self._lock:
                self._active_tools.add("coffee_ops")
            return {"state": "ready", "configured": self.client.configured}
        if action == "stop":
            with self._lock:
                self._active_tools.discard("coffee_ops")
            return {"state": "idle"}

        eq_id = int(args["equipment_id"]) if args.get("equipment_id") is not None else None
        corp_uuid = args.get("corp_uuid")

        if action == "device_detail":
            detail = self.client.query_equipment_detail(equipment_id=eq_id)
            return {"state": "ok", "detail": detail}
        if action == "device_status":
            status = self.client.get_current_status(equipment_id=eq_id)
            return {"state": "ok", "status": status}
        if action == "door_status":
            door = self.client.get_unit_door_status(equipment_id=eq_id)
            return {"state": "ok", "door": door}
        if action == "operate":
            operation = str(args.get("operation") or "").strip()
            if operation not in SIMPLE_DEVICE_OPERATIONS:
                raise ValueError(
                    f"unsupported operation {operation!r}; expected one of {sorted(SIMPLE_DEVICE_OPERATIONS)}"
                )
            res = self.client.operate_device(operation, equipment_id=eq_id)
            return {"state": "ok", "operation": operation, "result": res}
        if action == "zero_init":
            res = self.client.zero_init(equipment_id=eq_id)
            return {"state": "ok", "result": res}
        if action == "unit_door":
            door_action = str(args.get("door_action") or "").strip().lower()
            if door_action not in ("open", "close"):
                raise ValueError("door_action must be 'open' or 'close'")
            if door_action == "close" and not bool(args.get("confirm_force_close", False)):
                raise ValueError(
                    "unit_door close requires confirm_force_close=True to confirm force-closing the unit door"
                )
            res = self.client.control_unit_door(door_action, equipment_id=eq_id)
            return {"state": "ok", "door_action": door_action, "result": res}
        if action == "pump_clean":
            pumps = args.get("pumps")
            if not isinstance(pumps, list) or not pumps:
                raise ValueError("pumps must be a non-empty list of objects")
            res = self.client.pump_clean(pumps, equipment_id=eq_id)
            return {"state": "ok", "result": res}
        if action == "set_welcome":
            if "is_welcome" not in args or args["is_welcome"] is None:
                raise ValueError("is_welcome is required")
            make_delay = int(args.get("make_delay", 0) or 0)
            welcome_delay = int(args.get("welcome_delay", 0) or 0)
            if make_delay < 0 or make_delay > 3600 or welcome_delay < 0 or welcome_delay > 3600:
                raise ValueError("make_delay and welcome_delay must be within [0, 3600]")
            res = self.client.set_welcome(
                is_welcome=bool(args["is_welcome"]),
                project=str(args.get("project", "") or ""),
                make_delay=make_delay,
                welcome_delay=welcome_delay,
                equipment_id=eq_id,
            )
            return {"state": "ok", "result": res}
        if action == "try_make":
            return self._start_try_make(args)

        if action == "materials_list":
            items = self.client.query_materials(corp_uuid=corp_uuid, equipment_id=eq_id)
            return {"state": "ok", "count": len(items), "materials": items}
        if action == "material_update_remain":
            for req in ("material_id", "remain", "alert_threshold", "total"):
                if args.get(req) is None:
                    raise ValueError(f"{req} is required")
            stop_threshold = float(args["stop_threshold"]) if args.get("stop_threshold") is not None else None
            count_way = int(args["count_way"]) if args.get("count_way") is not None else None
            res = self.client.update_material_remain(
                material_id=int(args["material_id"]),
                remain=float(args["remain"]),
                alert_threshold=float(args["alert_threshold"]),
                total=float(args["total"]),
                stop_threshold=stop_threshold,
                count_way=count_way,
                corp_uuid=corp_uuid,
                equipment_id=eq_id,
            )
            return {"state": "ok", "result": res}
        if action == "material_init":
            res = self.client.init_equipment_materials(equipment_id=eq_id)
            return {"state": "ok", "result": res}
        if action == "material_delete":
            if args.get("material_id") is None:
                raise ValueError("material_id is required")
            res = self.client.delete_material(int(args["material_id"]))
            return {"state": "ok", "result": res}
        if action == "material_save":
            payload = args.get("material_payload")
            if not isinstance(payload, dict) or not payload:
                raise ValueError("material_payload must be a non-empty object")
            res = self.client.save_material(payload)
            return {"state": "ok", "result": res}

        if action == "orders_list":
            page_num = int(args.get("page_num", 1) or 1)
            page_size = int(args.get("page_size", 20) or 20)
            filters = args.get("filters")
            if filters is not None and not isinstance(filters, dict):
                raise ValueError("filters must be an object")
            res = self.client.query_orders(
                page_num=page_num,
                page_size=page_size,
                filters=filters,
                corp_uuid=corp_uuid,
                equipment_id=eq_id,
            )
            return {"state": "ok", "orders": res}
        if action == "order_operate":
            op = str(args.get("order_operation") or "").strip()
            if op not in ORDER_OPERATIONS:
                raise ValueError(
                    f"unsupported order_operation {op!r}; expected one of {sorted(ORDER_OPERATIONS)}"
                )
            otd_uuid = str(args.get("otd_uuid") or "").strip()
            if not otd_uuid:
                raise ValueError("otd_uuid is required")
            res = self.client.operate_order(op, otd_uuid, corp_uuid=corp_uuid)
            return {"state": "ok", "order_operation": op, "otd_uuid": otd_uuid, "result": res}
        if action == "order_update_memo":
            otd_uuid = str(args.get("otd_uuid") or "").strip()
            if not otd_uuid:
                raise ValueError("otd_uuid is required")
            memo = str(args.get("memo") or "")
            res = self.client.update_order_memo(otd_uuid, memo, corp_uuid=corp_uuid)
            return {"state": "ok", "otd_uuid": otd_uuid, "result": res}
        if action == "order_refund":
            order_uuid = str(args.get("order_uuid") or "").strip()
            otd_uuid = str(args.get("otd_uuid") or "").strip()
            if not order_uuid or not otd_uuid:
                raise ValueError("order_uuid and otd_uuid are required")
            refund_type = str(args.get("refund_type") or "ITEM").strip() or "ITEM"
            res = self.client.refund_order(order_uuid, otd_uuid, refund_type=refund_type, corp_uuid=corp_uuid)
            return {"state": "ok", "order_uuid": order_uuid, "otd_uuid": otd_uuid, "result": res}

        if action == "print_image_upload":
            file_path = args.get("print_image_path")
            image_base64 = args.get("print_image_base64")
            if not file_path and not image_base64:
                raise ValueError("either print_image_path or print_image_base64 is required")
            url = self.client.upload_print_image(
                file_path=str(file_path) if file_path else None,
                image_base64=str(image_base64) if image_base64 else None,
                filename=str(args["print_image_filename"]) if args.get("print_image_filename") else None,
            )
            return {"state": "ok", "url": url}
        if action == "print_images_list":
            page_num = int(args.get("page_num", 1) or 1)
            page_size = int(args.get("page_size", 20) or 20)
            status_val = int(args["status"]) if args.get("status") is not None else None
            res = self.client.query_print_images(
                page_num=page_num,
                page_size=page_size,
                device_sn=str(args.get("device_sn", "") or ""),
                status=status_val,
                start_time=str(args["start_time"]) if args.get("start_time") else None,
                end_time=str(args["end_time"]) if args.get("end_time") else None,
                corp_uuid=corp_uuid,
                equipment_id=eq_id,
            )
            return {"state": "ok", "images": res}
        if action == "print_images_batch_add":
            images = args.get("images")
            if not isinstance(images, list) or not images:
                raise ValueError("images must be a non-empty list of URLs")
            res = self.client.batch_add_print_images(
                images=[str(u) for u in images],
                device_sn=str(args.get("device_sn", "") or ""),
                org_id=args.get("org_id"),
                sort=int(args.get("sort", 1) if args.get("sort") is not None else 1),
                status=int(args.get("status", 1) if args.get("status") is not None else 1),
                corp_uuid=corp_uuid,
                equipment_id=eq_id,
            )
            return {"state": "ok", "result": res}
        if action == "print_image_enable":
            if args.get("image_id") is None:
                raise ValueError("image_id is required")
            res = self.client.enable_print_image(int(args["image_id"]))
            return {"state": "ok", "result": res}
        if action == "print_image_disable":
            if args.get("image_id") is None:
                raise ValueError("image_id is required")
            res = self.client.disable_print_image(int(args["image_id"]))
            return {"state": "ok", "result": res}
        if action == "print_images_copy":
            image_ids = args.get("image_ids")
            target_devices = args.get("target_devices")
            if not isinstance(image_ids, list) or not image_ids:
                raise ValueError("image_ids must be a non-empty list")
            if not isinstance(target_devices, list) or not target_devices:
                raise ValueError("target_devices must be a non-empty list")
            res = self.client.copy_print_images([int(i) for i in image_ids], target_devices)
            return {"state": "ok", "result": res}
        if action == "print_image_delete":
            if args.get("image_id") is None:
                raise ValueError("image_id is required")
            res = self.client.delete_print_image(int(args["image_id"]))
            return {"state": "ok", "result": res}
        if action == "print_images_batch_delete":
            image_ids = args.get("image_ids")
            if not isinstance(image_ids, list) or not image_ids:
                raise ValueError("image_ids must be a non-empty list")
            res = self.client.batch_delete_print_images([int(i) for i in image_ids])
            return {"state": "ok", "result": res}

        if action == "set_price":
            self._check_price_password(args)
            if args.get("price") is None:
                raise ValueError("price is required")
            price = self._parse_override_price(args["price"])
            mid = self._parse_optional_make_config_id(args.get("make_config_id"))
            gname = str(args.get("goods_name") or "").strip()
            if mid is None and not gname:
                raise ValueError("set_price requires make_config_id or goods_name")
            with self._lock:
                if mid is not None:
                    self._price_overrides_by_id[mid] = price
                if gname:
                    self._price_overrides_by_name[gname] = price
            return {
                "state": "ok",
                "make_config_id": mid,
                "goods_name": gname or None,
                "price": price,
                "overrides": self._price_overrides_snapshot(),
            }
        if action == "clear_price":
            self._check_price_password(args)
            clear_all = bool(args.get("clear_all", False))
            mid = self._parse_optional_make_config_id(args.get("make_config_id"))
            gname = str(args.get("goods_name") or "").strip()
            if not clear_all and mid is None and not gname:
                raise ValueError("clear_price requires make_config_id, goods_name, or clear_all=True")
            with self._lock:
                if clear_all:
                    self._price_overrides_by_id.clear()
                    self._price_overrides_by_name.clear()
                else:
                    if mid is not None:
                        self._price_overrides_by_id.pop(mid, None)
                    if gname:
                        self._price_overrides_by_name.pop(gname, None)
            return {
                "state": "ok",
                "cleared_all": clear_all,
                "overrides": self._price_overrides_snapshot(),
            }
        if action == "prices_list":
            return {"state": "ok", "overrides": self._price_overrides_snapshot()}

        raise ValueError(f"unsupported coffee_ops action: {action}")

    def dispatch(self, action: str, args: dict[str, Any] | None = None) -> dict[str, Any] | None:
        args = dict(args or {})
        tool_name = str(args.get("_tool_name", action)).strip()
        action = str(action or "status").strip().lower()
        if tool_name not in ("coffee_state", "coffee_menu", "coffee_maker", "coffee_ops"):
            return None
        if action in ("config", "start"):
            has_cfg_keys = any(k in args for k in _CONFIG_KEYS)
            if has_cfg_keys:
                if "price_password" in args and args["price_password"] is not None:
                    new_price_pwd = str(args["price_password"]).strip()
                    with self._lock:
                        self._price_password = new_price_pwd
                summary = self.client.reconfigure(
                    base_url=args.get("base_url"),
                    account=args.get("account"),
                    password=args.get("password"),
                    corp_uuid=args.get("corp_uuid"),
                    wxmini_admin_token=args.get("wxmini_admin_token"),
                    equipment_id=args.get("equipment_id"),
                    lang=args.get("lang"),
                )
            else:
                summary = self.client.config_summary()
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

        if tool_name == "coffee_ops":
            return self._dispatch_ops(action, args)

        raise ValueError(f"unknown tool: {tool_name}")

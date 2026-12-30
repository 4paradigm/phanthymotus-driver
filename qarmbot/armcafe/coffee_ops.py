"""ArmCafe O&M (coffee_ops) action dispatch helpers."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

if __package__:
    from .coffee_client import ORDER_OPERATIONS, SIMPLE_DEVICE_OPERATIONS, parse_equipment_id
else:
    from coffee_client import ORDER_OPERATIONS, SIMPLE_DEVICE_OPERATIONS, parse_equipment_id

if TYPE_CHECKING:
    from .coffee_plugin import CoffeePlugin

# Allowed isBusy status codes per hardware operation.
# 200=idle, 406=out_of_materials, 415=not_operating.
# 423 (busy/making), 410 (offline), 409 (config_error), 0/unknown, and query
# failures remain blocked for every hardware op.
# Arm/door/pump/greeting motion commands stay gated at {200} until per-action
# real-machine verification confirms safety in 406/415; power/operating/cleaning
# commands allow 406/415 (415 + device_status=1 normal observed on device 12).
_IDLE_ONLY_STATUSES: frozenset[int] = frozenset({200})
_MAINTENANCE_ALLOWED_STATUSES: frozenset[int] = frozenset({200, 406, 415})
HARDWARE_OP_ALLOWED_STATUSES: dict[str, frozenset[int]] = {
    "turnOn": _MAINTENANCE_ALLOWED_STATUSES,
    "turnOff": _MAINTENANCE_ALLOWED_STATUSES,
    "poweron": _MAINTENANCE_ALLOWED_STATUSES,
    "poweroff": _MAINTENANCE_ALLOWED_STATUSES,
    "armreset": _IDLE_ONLY_STATUSES,
    "recovery": _MAINTENANCE_ALLOWED_STATUSES,
    "clean": _MAINTENANCE_ALLOWED_STATUSES,
    "disinfection": _MAINTENANCE_ALLOWED_STATUSES,
    "jugclean": _MAINTENANCE_ALLOWED_STATUSES,
    "jugback": _MAINTENANCE_ALLOWED_STATUSES,
    "sinkclean": _MAINTENANCE_ALLOWED_STATUSES,
    "syrupclean": _MAINTENANCE_ALLOWED_STATUSES,
    "zero_init": _IDLE_ONLY_STATUSES,
    "unit_door": _IDLE_ONLY_STATUSES,
    "pump_clean": _IDLE_ONLY_STATUSES,
    "set_welcome": _IDLE_ONLY_STATUSES,
}

def dispatch_ops(plugin: CoffeePlugin, action: str, args: dict[str, Any]) -> dict[str, Any]:
    """Handle all coffee_ops actions on behalf of CoffeePlugin."""
    if action == "info":
        is_active = plugin.is_tool_active("coffee_ops")
        return {
            "state": "ready" if is_active else "idle",
            "tool": "coffee_ops",
            "configured": plugin.client.configured,
            "config": plugin.client.config_summary(),
            "supported_device_operations": sorted(SIMPLE_DEVICE_OPERATIONS),
            "ops_password_configured": plugin.ops_password_configured,
            "supported_order_operations": sorted(ORDER_OPERATIONS),
            **plugin.acp_status(),
        }
    if action == "start":
        plugin.start_card("coffee_ops")
        return {"state": "ready", "configured": plugin.client.configured}
    if action == "stop":
        plugin.set_tool_active("coffee_ops", False)
        return {"state": "idle"}

    plugin.verify_ops_password(args.get("ops_password"))

    if action == "equipments":
        items = plugin.client.query_equipments(
            corp_uuid=args.get("corp_uuid"),
            include_sub_corp=int(args.get("include_sub_corp", 0) or 0),
            page_num=int(args.get("page_num", 1) or 1),
            page_size=int(args.get("page_size", 20) or 20),
        )
        return {"state": "ok", "count": len(items), "equipments": items}

    eq_id = parse_equipment_id(args.get("equipment_id"))
    corp_uuid = args.get("corp_uuid")

    if action == "device_detail":
        detail = plugin.client.query_equipment_detail(equipment_id=eq_id)
        return {"state": "ok", "detail": detail}
    if action == "device_status":
        status = plugin.client.get_current_status(equipment_id=eq_id)
        return {"state": "ok", "status": status}
    if action == "door_status":
        door = plugin.client.get_unit_door_status(equipment_id=eq_id)
        return {"state": "ok", "door": door}

    if action == "operate":
        operation = str(args.get("operation") or "").strip()
        if operation not in SIMPLE_DEVICE_OPERATIONS:
            raise ValueError(
                f"unsupported operation {operation!r}; expected one of {sorted(SIMPLE_DEVICE_OPERATIONS)}"
            )
        with plugin.acquire_hardware_op(
            f"coffee_ops.operate({operation})",
            equipment_id=eq_id,
            allowed_statuses=HARDWARE_OP_ALLOWED_STATUSES.get(operation, frozenset({200})),
        ) as target_id:
            res = plugin.client.operate_device(operation, equipment_id=target_id)
        return {"state": "ok", "operation": operation, "result": res}
    if action == "zero_init":
        with plugin.acquire_hardware_op(
            "coffee_ops.zero_init",
            equipment_id=eq_id,
            allowed_statuses=HARDWARE_OP_ALLOWED_STATUSES["zero_init"],
        ) as target_id:
            res = plugin.client.zero_init(equipment_id=target_id)
        return {"state": "ok", "result": res}
    if action == "unit_door":
        door_action = str(args.get("door_action") or "").strip().lower()
        if door_action not in ("open", "close"):
            raise ValueError("door_action must be 'open' or 'close'")
        with plugin.acquire_hardware_op(
            "coffee_ops.unit_door",
            equipment_id=eq_id,
            allowed_statuses=HARDWARE_OP_ALLOWED_STATUSES["unit_door"],
        ) as target_id:
            res = plugin.client.control_unit_door(door_action, equipment_id=target_id)
        return {"state": "ok", "door_action": door_action, "result": res}
    if action == "pump_clean":
        pumps = args.get("pumps")
        if not isinstance(pumps, list) or not pumps:
            raise ValueError("pumps must be a non-empty list of objects")
        with plugin.acquire_hardware_op(
            "coffee_ops.pump_clean",
            equipment_id=eq_id,
            allowed_statuses=HARDWARE_OP_ALLOWED_STATUSES["pump_clean"],
        ) as target_id:
            res = plugin.client.pump_clean(pumps, equipment_id=target_id)
        return {"state": "ok", "result": res}
    if action == "set_welcome":
        is_welcome = args.get("is_welcome")
        if isinstance(is_welcome, str):
            is_welcome = {"true": True, "false": False}.get(is_welcome.strip().lower())
        if not isinstance(is_welcome, bool):
            raise ValueError("is_welcome is required and must explicitly select On or Off")
        make_delay = int(args.get("make_delay", 0) or 0)
        welcome_delay = int(args.get("welcome_delay", 0) or 0)
        if make_delay < 0 or make_delay > 3600 or welcome_delay < 0 or welcome_delay > 3600:
            raise ValueError("make_delay and welcome_delay must be within [0, 3600]")
        with plugin.acquire_hardware_op(
            "coffee_ops.set_welcome",
            equipment_id=eq_id,
            allowed_statuses=HARDWARE_OP_ALLOWED_STATUSES["set_welcome"],
        ) as target_id:
            res = plugin.client.set_welcome(
                is_welcome=is_welcome,
                project=str(args.get("project", "") or ""),
                make_delay=make_delay,
                welcome_delay=welcome_delay,
                equipment_id=target_id,
            )
        return {"state": "ok", "result": res}
    if action == "try_make":
        return plugin.start_try_make(args)

    if action == "materials_list":
        items = plugin.client.query_materials(corp_uuid=corp_uuid, equipment_id=eq_id)
        return {"state": "ok", "count": len(items), "materials": items}
    if action == "material_update_remain":
        for req in ("material_id", "remain", "alert_threshold", "total"):
            if args.get(req) is None:
                raise ValueError(f"{req} is required")
        stop_threshold = float(args["stop_threshold"]) if args.get("stop_threshold") is not None else None
        count_way = args.get("count_way")
        count_way = int(count_way) if count_way not in (None, "") else None
        res = plugin.client.update_material_remain(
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
        res = plugin.client.init_equipment_materials(equipment_id=eq_id)
        return {"state": "ok", "result": res}
    if action == "material_delete":
        if args.get("material_id") is None:
            raise ValueError("material_id is required")
        res = plugin.client.delete_material(int(args["material_id"]))
        return {"state": "ok", "result": res}
    if action == "material_save":
        payload = args.get("material_payload")
        if not isinstance(payload, dict) or not payload:
            raise ValueError("material_payload must be a non-empty object")
        res = plugin.client.save_material(payload)
        return {"state": "ok", "result": res}

    if action == "orders_list":
        page_num = int(args.get("page_num", 1) or 1)
        page_size = int(args.get("page_size", 20) or 20)
        filters = args.get("filters")
        if filters is not None and not isinstance(filters, dict):
            raise ValueError("filters must be an object")
        res = plugin.client.query_orders(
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
        res = plugin.client.operate_order(op, otd_uuid, corp_uuid=corp_uuid)
        return {"state": "ok", "order_operation": op, "otd_uuid": otd_uuid, "result": res}
    if action == "order_update_memo":
        otd_uuid = str(args.get("otd_uuid") or "").strip()
        if not otd_uuid:
            raise ValueError("otd_uuid is required")
        memo = str(args.get("memo") or "")
        res = plugin.client.update_order_memo(otd_uuid, memo, corp_uuid=corp_uuid)
        return {"state": "ok", "otd_uuid": otd_uuid, "result": res}
    if action == "order_refund":
        order_uuid = str(args.get("order_uuid") or "").strip()
        otd_uuid = str(args.get("otd_uuid") or "").strip()
        if not order_uuid or not otd_uuid:
            raise ValueError("order_uuid and otd_uuid are required")
        refund_type = str(args.get("refund_type") or "ITEM").strip() or "ITEM"
        res = plugin.client.refund_order(order_uuid, otd_uuid, refund_type=refund_type, corp_uuid=corp_uuid)
        return {"state": "ok", "order_uuid": order_uuid, "otd_uuid": otd_uuid, "result": res}

    if action == "print_image_upload":
        file_path = args.get("print_image_path")
        image_base64 = args.get("print_image_base64")
        if not file_path and not image_base64:
            raise ValueError("either print_image_path or print_image_base64 is required")
        url = plugin.client.upload_print_image(
            file_path=str(file_path) if file_path else None,
            image_base64=str(image_base64) if image_base64 else None,
            filename=str(args["print_image_filename"]) if args.get("print_image_filename") else None,
        )
        return {"state": "ok", "url": url}

    if action in ("set_on_sale", "set_off_sale"):
        on_sale = action == "set_on_sale"
        field = "off_sale_drink" if on_sale else "on_sale_drink"
        menu_id = str(args.get(field) or "").strip()
        if not menu_id.isascii() or not menu_id.isdecimal() or int(menu_id) < 1:
            raise ValueError(f"Select a drink using {field}")
        return plugin.set_menu_sale_state(int(menu_id), on_sale=on_sale)

    if action == "prices_list":
        return {"state": "ok", "overrides": plugin.price_overrides_snapshot()}
    if action == "set_price":
        if plugin.payment_required:
            raise ValueError(
                "当前已启用 Agent Core 统一收款模式，定价已收口到 Agent Core 后台「设置 → 支付管理 → 商品与定价」，"
                "禁止在 coffee_ops 重复改价以免价格冲突（若为免收费/本地演示部署，可显式设 ARMCAFE_PAYMENT_REQUIRED=0）。"
            )
        goods_name = str(args.get("goods_name") or "").strip()
        if not goods_name:
            raise ValueError("goods_name is required")
        if "price" not in args or args.get("price") is None:
            raise ValueError("price is required")
        res = plugin.set_price_override(goods_name, args["price"])
        return {"state": "ok", **res}
    if action == "clear_price":
        if plugin.payment_required:
            raise ValueError(
                "当前已启用 Agent Core 统一收款模式，请在 Agent Core 后台「设置 → 支付管理 → 商品与定价」管理售价"
                "（若为免收费/本地演示部署，可显式设 ARMCAFE_PAYMENT_REQUIRED=0）。"
            )
        res = plugin.clear_price_override(args.get("goods_name"))
        return {"state": "ok", **res}

    raise ValueError(f"unsupported coffee_ops action: {action}")

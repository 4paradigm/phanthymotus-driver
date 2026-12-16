"""ArmCafe O&M (coffee_ops) action dispatch helpers."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

if __package__:
    from .coffee_client import ORDER_OPERATIONS, SIMPLE_DEVICE_OPERATIONS
else:
    from coffee_client import ORDER_OPERATIONS, SIMPLE_DEVICE_OPERATIONS

if TYPE_CHECKING:
    from .coffee_plugin import CoffeePlugin

# Device operations that physically cut power, stop operations, or move/reset the arm.
DANGEROUS_DEVICE_OPERATIONS: frozenset[str] = frozenset({"poweroff", "armreset", "turnOff"})

# All hardware-moving / power / cleaning ops blocked while an active brew is running.
BREW_MUTEX_OPS: frozenset[str] = frozenset({"operate", "zero_init", "unit_door", "pump_clean"})


def _require_confirm(args: dict[str, Any], label: str) -> None:
    if not bool(args.get("confirm", False)):
        raise ValueError(f"{label} requires confirm=True to execute")


def dispatch_ops(plugin: CoffeePlugin, action: str, args: dict[str, Any]) -> dict[str, Any]:
    """Handle all coffee_ops actions on behalf of CoffeePlugin."""
    if action == "info":
        with plugin._lock:
            is_active = "coffee_ops" in plugin._active_tools
        return {
            "state": "ready" if is_active else "idle",
            "tool": "coffee_ops",
            "configured": plugin.client.configured,
            "config": plugin.client.config_summary(),
            "supported_device_operations": sorted(SIMPLE_DEVICE_OPERATIONS),
            "supported_order_operations": sorted(ORDER_OPERATIONS),
        }
    if action == "start":
        plugin._require_authenticated_for_start("coffee_ops")
        with plugin._lock:
            plugin._active_tools.add("coffee_ops")
        return {"state": "ready", "configured": plugin.client.configured}
    if action == "stop":
        with plugin._lock:
            plugin._active_tools.discard("coffee_ops")
        return {"state": "idle"}

    eq_id = int(args["equipment_id"]) if args.get("equipment_id") is not None else None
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

    if action in BREW_MUTEX_OPS:
        plugin._ensure_no_active_brew(f"coffee_ops.{action}")

    if action == "operate":
        operation = str(args.get("operation") or "").strip()
        if operation not in SIMPLE_DEVICE_OPERATIONS:
            raise ValueError(
                f"unsupported operation {operation!r}; expected one of {sorted(SIMPLE_DEVICE_OPERATIONS)}"
            )
        if operation in DANGEROUS_DEVICE_OPERATIONS:
            _require_confirm(args, f"operate({operation})")
        res = plugin.client.operate_device(operation, equipment_id=eq_id)
        return {"state": "ok", "operation": operation, "result": res}
    if action == "zero_init":
        _require_confirm(args, "zero_init")
        res = plugin.client.zero_init(equipment_id=eq_id)
        return {"state": "ok", "result": res}
    if action == "unit_door":
        door_action = str(args.get("door_action") or "").strip().lower()
        if door_action not in ("open", "close"):
            raise ValueError("door_action must be 'open' or 'close'")
        if door_action == "close" and not bool(args.get("confirm_force_close", False)):
            raise ValueError(
                "unit_door close requires confirm_force_close=True to confirm force-closing the unit door"
            )
        res = plugin.client.control_unit_door(door_action, equipment_id=eq_id)
        return {"state": "ok", "door_action": door_action, "result": res}
    if action == "pump_clean":
        pumps = args.get("pumps")
        if not isinstance(pumps, list) or not pumps:
            raise ValueError("pumps must be a non-empty list of objects")
        res = plugin.client.pump_clean(pumps, equipment_id=eq_id)
        return {"state": "ok", "result": res}
    if action == "set_welcome":
        if "is_welcome" not in args or args["is_welcome"] is None:
            raise ValueError("is_welcome is required")
        make_delay = int(args.get("make_delay", 0) or 0)
        welcome_delay = int(args.get("welcome_delay", 0) or 0)
        if make_delay < 0 or make_delay > 3600 or welcome_delay < 0 or welcome_delay > 3600:
            raise ValueError("make_delay and welcome_delay must be within [0, 3600]")
        res = plugin.client.set_welcome(
            is_welcome=bool(args["is_welcome"]),
            project=str(args.get("project", "") or ""),
            make_delay=make_delay,
            welcome_delay=welcome_delay,
            equipment_id=eq_id,
        )
        return {"state": "ok", "result": res}
    if action == "try_make":
        return plugin._start_try_make(args)

    if action == "materials_list":
        items = plugin.client.query_materials(corp_uuid=corp_uuid, equipment_id=eq_id)
        return {"state": "ok", "count": len(items), "materials": items}
    if action == "material_update_remain":
        for req in ("material_id", "remain", "alert_threshold", "total"):
            if args.get(req) is None:
                raise ValueError(f"{req} is required")
        stop_threshold = float(args["stop_threshold"]) if args.get("stop_threshold") is not None else None
        count_way = int(args["count_way"]) if args.get("count_way") is not None else None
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
        _require_confirm(args, "material_init")
        res = plugin.client.init_equipment_materials(equipment_id=eq_id)
        return {"state": "ok", "result": res}
    if action == "material_delete":
        if args.get("material_id") is None:
            raise ValueError("material_id is required")
        _require_confirm(args, "material_delete")
        res = plugin.client.delete_material(int(args["material_id"]))
        return {"state": "ok", "result": res}
    if action == "material_save":
        payload = args.get("material_payload")
        if not isinstance(payload, dict) or not payload:
            raise ValueError("material_payload must be a non-empty object")
        _require_confirm(args, "material_save")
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
        _require_confirm(args, "order_refund")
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
    if action == "print_images_list":
        page_num = int(args.get("page_num", 1) or 1)
        page_size = int(args.get("page_size", 20) or 20)
        status_val = int(args["status"]) if args.get("status") is not None else None
        res = plugin.client.query_print_images(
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
        res = plugin.client.batch_add_print_images(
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
        res = plugin.client.enable_print_image(int(args["image_id"]))
        return {"state": "ok", "result": res}
    if action == "print_image_disable":
        if args.get("image_id") is None:
            raise ValueError("image_id is required")
        res = plugin.client.disable_print_image(int(args["image_id"]))
        return {"state": "ok", "result": res}
    if action == "print_images_copy":
        image_ids = args.get("image_ids")
        target_devices = args.get("target_devices")
        if not isinstance(image_ids, list) or not image_ids:
            raise ValueError("image_ids must be a non-empty list")
        if not isinstance(target_devices, list) or not target_devices:
            raise ValueError("target_devices must be a non-empty list")
        res = plugin.client.copy_print_images([int(i) for i in image_ids], target_devices)
        return {"state": "ok", "result": res}
    if action == "print_image_delete":
        if args.get("image_id") is None:
            raise ValueError("image_id is required")
        _require_confirm(args, "print_image_delete")
        res = plugin.client.delete_print_image(int(args["image_id"]))
        return {"state": "ok", "result": res}
    if action == "print_images_batch_delete":
        image_ids = args.get("image_ids")
        if not isinstance(image_ids, list) or not image_ids:
            raise ValueError("image_ids must be a non-empty list")
        _require_confirm(args, "print_images_batch_delete")
        res = plugin.client.batch_delete_print_images([int(i) for i in image_ids])
        return {"state": "ok", "result": res}

    if action == "prices_list":
        return {"state": "ok", "overrides": plugin._price_overrides_snapshot()}

    raise ValueError(f"unsupported coffee_ops action: {action}")

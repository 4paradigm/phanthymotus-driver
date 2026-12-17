"""Schema builders for ArmCafe driver cards (coffee_state, coffee_menu, coffee_maker, coffee_ops)."""

from __future__ import annotations

from typing import Any

from common.vendor_runtime import action_schema, tool


_OPERATION_OPTIONS: list[dict[str, str]] = [
    {"const": "turnOn", "title": "turnOn"},
    {"const": "turnOff", "title": "turnOff"},
    {"const": "poweron", "title": "poweron"},
    {"const": "poweroff", "title": "poweroff"},
    {"const": "armreset", "title": "armreset"},
    {"const": "recovery", "title": "recovery"},
    {"const": "clean", "title": "clean"},
    {"const": "disinfection", "title": "disinfection"},
    {"const": "jugclean", "title": "jugclean"},
    {"const": "jugback", "title": "jugback"},
    {"const": "sinkclean", "title": "sinkclean"},
    {"const": "syrupclean", "title": "syrupclean"},
]

_DOOR_ACTION_OPTIONS: list[dict[str, str]] = [
    {"const": "open", "title": "open"},
    {"const": "close", "title": "close"},
]

_ORDER_OPERATION_OPTIONS: list[dict[str, str]] = [
    {"const": "pause", "title": "pause"},
    {"const": "cancelPause", "title": "cancelPause"},
    {"const": "ignore", "title": "ignore"},
    {"const": "cancelIgnore", "title": "cancelIgnore"},
    {"const": "redo", "title": "redo"},
]

_MENU_STATE_OPTIONS: list[dict[str, Any]] = [
    {"const": 1, "title": "On sale"},
    {"const": 0, "title": "Off sale"},
    {"const": 2, "title": "Available"},
]

_INCLUDE_SUB_CORP_OPTIONS: list[dict[str, Any]] = [
    {"const": 0, "title": "Exclude subsidiaries"},
    {"const": 1, "title": "Include subsidiaries"},
]

_IMAGE_STATUS_OPTIONS: list[dict[str, Any]] = [
    {"const": 1, "title": "Enabled"},
    {"const": 0, "title": "Disabled"},
]


def build_shared_config_schema() -> dict[str, Any]:
    """Single shared configSchema exposed exclusively on coffee_state."""
    return {
        "type": "object",
        "properties": {
            "account": {
                "type": "string",
                "description": "千臂咖啡云端登录账号（手机号/用户名；填一次即共享给全部咖啡机卡片，也可通过环境变量 ARMCAFE_ACCOUNT 注入）",
                "scope": "shared",
                "x-sensitive": True,
            },
            "password": {
                "type": "string",
                "format": "password",
                "description": "千臂咖啡云端登录密码（也可通过环境变量 ARMCAFE_PASSWORD 注入）",
                "scope": "shared",
                "x-sensitive": True,
            },
            "corp_uuid": {
                "type": "string",
                "description": "企业 corpUUID（可选，留空自动从登录态获取）",
                "scope": "shared",
                "x-sensitive": True,
            },
            "wxmini_admin_token": {
                "type": "string",
                "format": "password",
                "description": "管理端上传拉花图所需的 wxminiAdminToken（可选，留空自动尝试普通登录态）",
                "scope": "shared",
                "x-sensitive": True,
            },
            "equipment_id": {
                "type": "integer",
                "minimum": 1,
                "description": "默认目标咖啡机设备 ID（正整数 >= 1；单台设备留空可自动发现）",
                "scope": "shared",
            },
            "lang": {
                "type": "string",
                "oneOf": [
                    {"const": "zh_cn", "title": "中文 (zh_cn)"},
                    {"const": "en_us", "title": "English (en_us)"},
                ],
                "default": "zh_cn",
                "description": "接口语言（默认中文 zh_cn）",
                "scope": "shared",
            },
            "ops_password": {
                "type": "string",
                "format": "password",
                "description": "受保护高危运维操作（关机/复位/停运/归零/强制关门/退款/物料重置与增删/删图/调价）所需的密码；无默认密码，未配置前受保护操作一律拒绝（也可通过环境变量 ARMCAFE_OPS_PASSWORD 注入）",
                "scope": "shared",
                "x-sensitive": True,
            },
        },
    }


def _choice(options: list[dict[str, Any]], **schema: Any) -> dict[str, Any]:
    # Canvas actuator fields use enum for the values and oneOf for their labels.
    return {**schema, "enum": [option["const"] for option in options], "oneOf": options}


def _menu_choice(
    options: list[dict[str, Any]],
    description: str,
    *,
    value_type: str = "string",
    prompt: str = "Select a drink",
) -> dict[str, Any]:
    placeholder = {"const": "", "title": prompt if options else "No drinks available"}
    schema: dict[str, Any] = {"type": value_type, "description": description}
    if value_type == "integer":
        schema.update(type=["integer", "string"], minimum=1)
    if options:
        schema["examples"] = [option["const"] for option in options]
    return _choice([placeholder, *options], **schema)


def build_coffee_tools(
    *,
    topics: dict[str, list[dict[str, str]]],
    max_cups_per_order: int,
    order_timeout_s: float,
    name_options: list[dict[str, Any]],
    id_options: list[dict[str, Any]],
    full_name_options: list[dict[str, Any]] | None = None,
    print_options: list[dict[str, Any]] | None = None,
) -> list[dict[str, Any]]:
    """Build all 4 ArmCafe MCP tool definitions."""
    # Sensors stream continuously via topic_out without exposing executable action forms.
    # Only coffee_state exposes configSchema so users maintain a single shared configuration.
    coffee_state_tool = tool(
        "coffee_state",
        "sensor",
        "千臂智能咖啡机状态传感器（持续发布在线状态、忙碌状态码与当前订单摘要；全局账密、设备 ID 与运维密码配置入口）",
        schema=None,
        topic_out=topics["coffee_state"],
    )
    coffee_state_tool["configSchema"] = build_shared_config_schema()

    coffee_menu_tool = tool(
        "coffee_menu",
        "sensor",
        "千臂智能咖啡机常驻菜单传感器（持续同步并发布可制作饮品列表，并同步完整菜单供下单/调价下拉刷新；复用 coffee_state 全局配置）",
        schema=None,
        topic_out=topics["coffee_menu"],
    )

    goods_name_prop = _menu_choice(name_options, "Select an available drink")

    maker_schema = action_schema(
        {
            "info": ([], "查看咖啡机下单控制卡说明与当前配置摘要"),
            "start": ([], "校验鉴权并激活下单控制卡"),
            "stop": ([], "停用下单控制卡（不中断云端已提交订单）"),
            "make": (
                ["goods_name", "count", "order_timeout_s"],
                "选择菜单饮品直接下单制作（无需传图，ACP 异步等待出杯）",
            ),
            "make_latte_art": (
                [
                    "goods_name",
                    "count",
                    "print_image_id",
                    "flower",
                    "print_image_path",
                    "print_image_base64",
                    "print_image_filename",
                    "order_timeout_s",
                ],
                "制作带艺术拉花/印花的饮品（传入拉花图 URL 或本地/Base64 图片，ACP 异步等待出杯）",
            ),
            "make_batch": (
                ["items", "order_timeout_s"],
                "一次合并下单多杯不同饮品（支持按杯配置拉花图，ACP 异步等待出杯）",
            ),
            "status": (
                ["otd_uuid"],
                "查询当前/最近订单状态，或传入 otd_uuid 查询云端单杯进度",
            ),
            "menu": (
                ["state"],
                "Query the on-sale, off-sale, or available menu",
            ),
            "equipments": (
                ["include_sub_corp", "page_num", "page_size"],
                "查询企业名下咖啡机设备列表",
            ),
        },
        {
            "goods_name": goods_name_prop,
            "count": _choice(
                [{"const": count, "title": f"{count} cup" if count == 1 else f"{count} cups"} for count in range(1, max_cups_per_order + 1)],
                type="integer",
                minimum=1,
                maximum=max_cups_per_order,
                default=1,
                description=f"下单杯数，限位范围 [1, {max_cups_per_order}]（默认 1）",
            ),
            "print_image_id": _choice(
                [{"const": "", "title": "Select a pattern (optional)" if print_options else "No gallery patterns available"},
                 *(print_options or [])],
                type=["integer", "string"],
                minimum=1,
                description="选择设备图库中已启用的印花图案。也可用图片 URL 或上传自定义图。",
            ),
            "flower": {
                "type": "string",
                "description": "艺术拉花/印花图片 URL（可选，非空 http/https 地址）",
            },
            "print_image_path": {
                "type": "string",
                "description": "本地拉花图片文件路径（须位于允许上传目录如 /tmp/armcafe_uploads 或 ARMCAFE_UPLOAD_DIR 内，JPEG/PNG，限位 < 2MB）",
            },
            "print_image_base64": {
                "type": "string",
                "description": "Base64 拉花图片数据（支持 data:image/... 前缀，JPEG/PNG，解码后限位 < 2MB，自动上传换取 flower URL）",
            },
            "print_image_filename": {
                "type": "string",
                "description": "上传拉花图片时使用的文件名（可选，如 art.png）",
            },
            "items": {
                "type": "array",
                "minItems": 1,
                "maxItems": max_cups_per_order,
                "description": (
                    f"多杯合并下单饮品列表，单笔总杯数限位 [1, {max_cups_per_order}]；"
                    "每项需包含 goodsName/makeConfigId/mcUUID 之一，可选 count 及拉花参数 flower/print_image_path/print_image_base64"
                ),
                "items": {
                    "type": "object",
                    "properties": {
                        "goodsName": goods_name_prop,
                        "makeConfigId": {"type": "integer", "minimum": 1, "description": "饮品配置 ID（正整数 >= 1）"},
                        "mcUUID": {"type": "string", "description": "饮品配置 UUID"},
                        "count": {
                            "type": "integer",
                            "minimum": 1,
                            "maximum": max_cups_per_order,
                            "default": 1,
                            "description": f"该饮品杯数，范围 [1, {max_cups_per_order}]（默认 1）",
                        },
                        "flower": {
                            "type": "string",
                            "description": "该杯艺术拉花/印花图片 URL（可选，非空 http/https 地址）",
                        },
                        "print_image_path": {
                            "type": "string",
                            "description": "该杯本地拉花图片路径（可选，须位于允许上传目录如 /tmp/armcafe_uploads 或 ARMCAFE_UPLOAD_DIR 内，JPEG/PNG，限位 < 2MB）",
                        },
                        "print_image_base64": {
                            "type": "string",
                            "description": "该杯 Base64 拉花图片数据（可选，JPEG/PNG，解码后限位 < 2MB，自动上传换取 flower URL）",
                        },
                        "print_image_filename": {
                            "type": "string",
                            "description": "该杯上传拉花图片时使用的文件名（可选，如 art.png）",
                        },
                    },
                },
            },
            "state": _choice(
                _MENU_STATE_OPTIONS, type="integer",
                default=1,
                description="Filter by On sale, Off sale, or Available (default: On sale)",
            ),
            "otd_uuid": {
                "type": "string",
                "description": "单杯制作单号 otdUUID（用于查询单杯实时制作进度）",
            },
            "include_sub_corp": _choice(
                _INCLUDE_SUB_CORP_OPTIONS, type="integer",
                default=0,
                description="查询设备列表时是否包含下级企业（默认不包含）",
            ),
            "page_num": {
                "type": "integer",
                "minimum": 1,
                "default": 1,
                "description": "分页页码，最小值为 1（默认 1）",
            },
            "page_size": {
                "type": "integer",
                "minimum": 1,
                "maximum": 100,
                "default": 20,
                "description": "每页返回条数，限位范围 [1, 100]（默认 20）",
            },
            "order_timeout_s": {
                "type": "number",
                "minimum": 10.0,
                "maximum": float(order_timeout_s),
                "description": f"本次制作轮询超时时间（秒），限位范围 [10, {int(order_timeout_s)}]（默认 {int(order_timeout_s)}）",
            },
        },
    )
    maker_schema["x-completion"] = {
        "actions": ["make", "make_latte_art", "make_batch"],
        "timeout": int(order_timeout_s) + 30,
    }
    maker_schema["x-resource"] = ["coffee_machine"]
    coffee_maker_tool = tool(
        "coffee_maker",
        "actuator",
        "千臂智能咖啡机下单制作控制卡（下拉选饮品直接下单、拉花印花下单、多杯合并下单与 ACP 异步等待出杯；复用 coffee_state 全局配置）",
        schema=maker_schema,
    )

    try_make_config_prop = _menu_choice(id_options, "选择试做饮品的配方", value_type="integer")

    full_goods_name_prop = _menu_choice(
        full_name_options if full_name_options is not None else name_options,
        "选择饮品（含已下架饮品）。清除单价覆盖时留空会清除全部。",
        prompt="No drink selected (clear all overrides)",
    )

    ops_schema = action_schema(
        {
            "info": ([], "查看咖啡机运维控制卡说明与当前配置摘要"),
            "start": ([], "校验鉴权并激活运维控制卡"),
            "stop": ([], "停用运维控制卡"),
            "device_detail": ([], "查询设备详情（序列号、型号、所属组织与配置信息）"),
            "device_status": ([], "查询设备实时运行状态（状态码 1~8 映射）"),
            "door_status": ([], "查询设备单元门/取杯门当前开关状态"),
            "operate": (
                ["operation", "ops_password"],
                "执行设备运维指令（开启/关闭运营、上下电、机械臂复位、故障恢复、各类清洗与消毒；poweroff/armreset/turnOff 需传密码）",
            ),
            "zero_init": (
                ["ops_password"],
                "执行设备归零初始化（需传密码，制作期间禁止执行）",
            ),
            "unit_door": (
                ["door_action", "ops_password"],
                "控制设备单元门开关（强制关门 close 需传密码，制作期间禁止执行）",
            ),
            "pump_clean": (["pumps"], "按泵配置列表执行泵管路清洗（制作期间禁止执行）"),
            "set_welcome": (
                ["is_welcome", "project", "make_delay", "welcome_delay"],
                "配置设备迎宾开关、迎宾项目与制作/迎宾延迟时间",
            ),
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
                ],
                "后台运维试做单杯饮品（下拉选配方，可选拉花图；ACP 异步等待完成）",
            ),
            "materials_list": ([], "查询设备物料列表与当前余量、告警阈值、停机阈值"),
            "material_update_remain": (
                ["material_id", "remain", "alert_threshold", "total", "stop_threshold", "count_way"],
                "更新指定物料余量、告警阈值、总量与停机阈值",
            ),
            "material_init": (["ops_password"], "初始化设备默认物料配置（需传密码）"),
            "material_delete": (["material_id", "ops_password"], "删除指定物料记录（需传密码）"),
            "material_save": (["material_payload", "ops_password"], "新增或保存物料配置对象（需传密码）"),
            "orders_list": (["page_num", "page_size", "filters"], "分页查询设备订单记录"),
            "order_operate": (["order_operation", "otd_uuid"], "对指定杯次执行暂停、取消暂停、忽略、取消忽略或重做"),
            "order_update_memo": (["otd_uuid", "memo"], "更新指定杯次订单运维备注"),
            "order_refund": (["order_uuid", "otd_uuid", "refund_type", "ops_password"], "对指定订单/杯次发起退款（需传密码）"),
            "print_image_upload": (["print_image_path", "print_image_base64", "print_image_filename"], "上传艺术拉花打印图片并返回云端 URL（JPEG/PNG，< 2MB）"),
            "print_images_list": (
                ["page_num", "page_size", "device_sn", "status", "start_time", "end_time"],
                "分页查询设备拉花打印图库列表",
            ),
            "print_images_batch_add": (
                ["images", "device_sn", "org_id", "sort", "status"],
                "批量将云端图片 URL 绑定到设备拉花打印图库",
            ),
            "print_image_enable": (["image_id"], "启用指定拉花打印图片"),
            "print_image_disable": (["image_id"], "禁用指定拉花打印图片"),
            "print_images_copy": (["image_ids", "target_devices"], "将指定拉花打印图片复制到目标设备列表"),
            "print_image_delete": (["image_id", "ops_password"], "删除指定拉花打印图片（需传密码）"),
            "print_images_batch_delete": (["image_ids", "ops_password"], "批量删除指定拉花打印图片（需传密码）"),
            "prices_list": ([], "只读查看当前生效的饮品单价覆盖列表"),
            "set_price": (
                ["goods_name", "price", "ops_password"],
                "设置指定饮品的单价覆盖（完整菜单下拉选品，需传密码）",
            ),
            "clear_price": (
                ["goods_name", "ops_password"],
                "清除指定饮品或全部饮品的单价覆盖（goods_name 留空清空全部，需传密码）",
            ),
        },
        {
            "operation": _choice(
                _OPERATION_OPTIONS, type="string",
                description="选择要执行的设备运维指令（poweroff/armreset/turnOff 需传 ops_password）",
            ),
            "ops_password": {
                "type": "string",
                "format": "password",
                "description": "🔒 向操作者索取密码后传入。执行受保护操作（关机/复位/停运/归零/强制关门/退款/物料重置与增删/删图/调价）时必须提供。",
            },
            "goods_name": full_goods_name_prop,
            "price": {
                "type": "number",
                "minimum": 0,
                "description": "饮品单价（元，非负有限数值且最多两位小数，拒绝小于 0.01 的非零小数；设为 0 表示免费）",
            },
            "door_action": _choice(
                _DOOR_ACTION_OPTIONS, type="string",
                description="选择单元门控制动作（强制关门需传 ops_password）",
            ),
            "pumps": {
                "type": "array",
                "minItems": 1,
                "description": "泵清洗参数列表（至少 1 项对象，包含泵编号及清洗时长等字段）",
                "items": {"type": "object"},
            },
            "is_welcome": _choice(
                [
                    {"const": "", "title": "Select an option"},
                    {"const": True, "title": "On"},
                    {"const": False, "title": "Off"},
                ],
                type=["boolean", "string"],
                description="选择是否开启迎宾动作",
            ),
            "project": {
                "type": "string",
                "default": "",
                "description": "迎宾动作项目标识（可选，留空表示默认项目）",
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
                "description": "试做饮品名称（可选）",
            },
            "size": {
                "type": "string",
                "default": "",
                "description": "试做杯型规格（可选，例如中杯/大杯）",
            },
            "bean_type": {
                "type": "string",
                "default": "",
                "description": "试做咖啡豆类型（可选）",
            },
            "flower": {
                "type": "string",
                "description": "试做拉花图片 URL（可选，非空 http/https 地址）",
            },
            "print_image_path": {
                "type": "string",
                "description": "本地拉花图片文件路径（须位于允许上传目录如 /tmp/armcafe_uploads 或 ARMCAFE_UPLOAD_DIR 内，JPEG/PNG，限位 < 2MB）",
            },
            "print_image_base64": {
                "type": "string",
                "description": "Base64 拉花图片数据（支持 data:image/... 前缀，JPEG/PNG，解码后限位 < 2MB）",
            },
            "print_image_filename": {
                "type": "string",
                "description": "上传拉花图片时使用的文件名（可选，如 art.png）",
            },
            "material_id": {
                "type": "integer",
                "minimum": 1,
                "description": "物料记录 ID（正整数 >= 1）",
            },
            "remain": {
                "type": "number",
                "minimum": 0,
                "description": "物料当前余量（非负数值 >= 0）",
            },
            "alert_threshold": {
                "type": "number",
                "minimum": 0,
                "description": "物料告警阈值（非负数值 >= 0）",
            },
            "total": {
                "type": "number",
                "minimum": 0,
                "description": "物料总容量（非负数值 >= 0）",
            },
            "stop_threshold": {
                "type": "number",
                "minimum": 0,
                "description": "物料停机阈值（可选，非负数值 >= 0；count_way=20 时不提交该字段）",
            },
            "count_way": _choice(
                [{"const": "", "title": "Use default"}, {"const": 10, "title": "By quantity"}, {"const": 20, "title": "By count"}],
                type=["integer", "string"],
                description="选择物料计量方式",
            ),
            "material_payload": {
                "type": "object",
                "description": "新增或保存物料时提交的完整物料对象（非空 JSON 对象）",
            },
            "page_num": {
                "type": "integer",
                "minimum": 1,
                "default": 1,
                "description": "分页页码，最小值为 1（默认 1）",
            },
            "page_size": {
                "type": "integer",
                "minimum": 1,
                "maximum": 100,
                "default": 20,
                "description": "每页返回条数，限位范围 [1, 100]（默认 20）",
            },
            "filters": {
                "type": "object",
                "description": "订单分页查询附加筛选条件对象（可选）",
            },
            "order_operation": _choice(
                _ORDER_OPERATION_OPTIONS, type="string",
                description="选择单杯订单运维指令",
            ),
            "otd_uuid": {
                "type": "string",
                "description": "单杯订单明细 UUID（otdUUID）",
            },
            "order_uuid": {
                "type": "string",
                "description": "主订单 UUID（orderUUID，退款接口必填）",
            },
            "memo": {
                "type": "string",
                "description": "订单运维备注内容",
            },
            "refund_type": {
                "type": "string",
                "default": "ITEM",
                "description": "退款类型（默认 ITEM）",
            },
            "device_sn": {
                "type": "string",
                "description": "设备序列号 SN（可选，留空自动补全）",
            },
            "status": _choice(
                [{"const": "", "title": "Use default"}, *_IMAGE_STATUS_OPTIONS],
                type=["integer", "string"],
                description="选择拉花图片启停状态（默认查询全部，新增时默认启用）",
            ),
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
                "description": "设备所属组织 ID（可选，留空自动补全）",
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
                "description": "复制图库的目标设备对象列表（至少 1 项）",
                "items": {"type": "object"},
            },
            "order_timeout_s": {
                "type": "number",
                "minimum": 10.0,
                "maximum": float(order_timeout_s),
                "description": f"后台试做轮询超时时间（秒），限位范围 [10, {int(order_timeout_s)}]（默认 {int(order_timeout_s)}）",
            },
        },
    )
    ops_schema["x-resource"] = ["coffee_machine"]
    ops_schema["x-is-dangerous"] = True
    ops_schema["x-completion"] = {"actions": ["try_make"], "timeout": int(order_timeout_s) + 30}
    coffee_ops_tool = tool(
        "coffee_ops",
        "actuator",
        "⚠ 受保护高危操作需要密码：执行 operate(poweroff/armreset/turnOff)、zero_init、unit_door(close)、material_init、material_save、material_delete、order_refund、print_image_delete、print_images_batch_delete、set_price、clear_price 前，必须先向操作者索取密码并通过 ops_password 参数传入。\n\n千臂智能咖啡机全量云端运维控制卡（设备启停/复位/清洗/门控/迎宾/试做、物料管理、订单运维与退款、拉花图库管理、饮品单价覆盖管理；复用 coffee_state 全局配置）",
        schema=ops_schema,
    )
    return [coffee_state_tool, coffee_menu_tool, coffee_maker_tool, coffee_ops_tool]

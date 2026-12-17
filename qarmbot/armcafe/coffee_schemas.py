"""Schema builders for ArmCafe driver cards (coffee_state, coffee_menu, coffee_maker, coffee_ops)."""

from __future__ import annotations

from typing import Any

from common.vendor_runtime import action_schema, tool

if __package__:
    from .coffee_client import ORDER_OPERATIONS, SIMPLE_DEVICE_OPERATIONS
else:
    from coffee_client import ORDER_OPERATIONS, SIMPLE_DEVICE_OPERATIONS


def build_shared_config_schema() -> dict[str, Any]:
    """Single shared configSchema exposed exclusively on coffee_state."""
    return {
        "type": "object",
        "properties": {
            "account": {
                "type": "string",
                "description": "千臂咖啡云端登录账号（手机号/用户名；填一次即共享给全部咖啡机卡片，也支持通过宿主机环境变量 ARMCAFE_ACCOUNT 注入，启动前须在表单或环境变量中提供）",
                "scope": "shared",
                "x-sensitive": True,
            },
            "password": {
                "type": "string",
                "format": "password",
                "description": "千臂咖啡云端登录密码（支持在宿主机通过环境变量 ARMCAFE_PASSWORD 注入，启动前须在表单或环境变量中提供）",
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
            "price_overrides_json": {
                "type": "string",
                "description": (
                    "运维单价覆盖 JSON（仅画布/运维配置生效，不暴露给 LLM 工具调用；直接影响云端下单单价/总额，请谨慎配置；"
                    "格式为 {\"饮品名称或makeConfigId\": 单价}，如 {\"拿铁\": 0.01, \"102\": 5.5}；"
                    "单价为非负有限数值且最多两位小数（拒绝小于 0.01 的非零小数），设为空对象 \"{}\" 可清除覆盖，留空字符串保持当前配置不变）"
                ),
                "scope": "shared",
                "x-sensitive": True,
            },
            "ops_password": {
                "type": "string",
                "format": "password",
                "description": (
                    "高危运维操作口令（也支持通过宿主机环境变量 ARMCAFE_OPS_PASSWORD 注入；"
                    "保护 operate 的 poweroff/armreset/turnOff、zero_init、unit_door 强制关门、material_init/save/delete、"
                    "order_refund、print_image_delete、print_images_batch_delete；留空则拒绝上述高危操作，空表单回放保持已有口令不变）"
                ),
                "scope": "shared",
                "x-sensitive": True,
            },
        },
    }


def _build_menu_name_prop(
    description: str,
    name_options: list[dict[str, Any]],
) -> dict[str, Any]:
    """Build a string property that hints cached menu names without rejecting newly added drinks."""
    prop: dict[str, Any] = {
        "type": "string",
        "description": description,
    }
    if name_options:
        prop["examples"] = [opt["const"] for opt in name_options]
        prop["anyOf"] = [
            {"oneOf": name_options},
            {"type": "string", "minLength": 1},
        ]
    return prop


def _build_menu_id_prop(
    description: str,
    id_options: list[dict[str, Any]],
) -> dict[str, Any]:
    """Build an integer property that hints cached menu IDs without rejecting newly added IDs."""
    prop: dict[str, Any] = {
        "type": "integer",
        "minimum": 1,
        "description": description,
    }
    if id_options:
        prop["examples"] = [opt["const"] for opt in id_options]
        prop["anyOf"] = [
            {"oneOf": id_options},
            {"type": "integer", "minimum": 1},
        ]
    return prop


def build_coffee_tools(
    *,
    topics: dict[str, list[dict[str, str]]],
    max_cups_per_order: int,
    order_timeout_s: float,
    name_options: list[dict[str, Any]],
    id_options: list[dict[str, Any]],
) -> list[dict[str, Any]]:
    """Build all 4 ArmCafe MCP tool definitions."""
    # Only coffee_state exposes configSchema so users maintain a single credential
    # form in the UI instead of four unsynced per-card forms; coffee_menu,
    # coffee_maker, and coffee_ops reuse the same backend CoffeeApiClient.
    state_schema = action_schema(
        {
            "info": ([], "查看千臂智能咖啡机状态传感器说明、输出话题与当前配置摘要"),
            "start": ([], "校验鉴权并启动咖啡机在线/忙碌状态后台轮询与 DDS 发布"),
            "stop": ([], "停止咖啡机状态后台轮询与 DDS 发布"),
            "status": ([], "立即拉取并返回咖啡机最新在线/忙碌状态与当前制作订单摘要"),
        },
        {},
    )
    coffee_state_tool = tool(
        "coffee_state",
        "sensor",
        "千臂智能咖啡机在线状态、忙碌状态码（isBusy）与当前制作订单摘要（全局账密与单价覆盖配置入口）",
        schema=state_schema,
        topic_out=topics["coffee_state"],
    )
    coffee_state_tool["configSchema"] = build_shared_config_schema()

    menu_schema = action_schema(
        {
            "info": ([], "查看千臂智能咖啡机菜单传感器说明、输出话题与当前配置摘要"),
            "start": ([], "校验鉴权并启动在售饮品菜单后台定期同步与 DDS 发布"),
            "stop": ([], "停止菜单后台轮询与 DDS 发布"),
            "status": (
                ["equipment_id", "corp_uuid", "state"],
                "立即同步并返回咖啡机在售饮品菜单（含 makeConfigId、mcUUID、名称与价格）",
            ),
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
            "state": {
                "type": "integer",
                "enum": [0, 1],
                "default": 1,
                "description": "菜单在售状态筛选：1=在售（默认），0=下架",
            },
        },
    )
    coffee_menu_tool = tool(
        "coffee_menu",
        "sensor",
        "千臂智能咖啡机常驻饮品菜单传感器（定期同步在售饮品 makeConfigId、mcUUID、名称与价格；复用 coffee_state 鉴权配置）",
        schema=menu_schema,
        topic_out=topics["coffee_menu"],
    )

    goods_name_prop = _build_menu_name_prop(
        "单杯快捷下单饮品名称（非空字符串，需与菜单返回的饮品名称匹配；菜单同步后自动提供实时选项提示，也支持直接输入新上架饮品名）",
        name_options,
    )
    make_config_id_prop = _build_menu_id_prop(
        "单杯快捷下单饮品配置 ID（正整数 >= 1；菜单同步后自动提供实时选项提示，也支持直接输入新上架饮品 ID）",
        id_options,
    )

    maker_schema = action_schema(
        {
            "info": ([], "查看千臂智能咖啡机控制卡说明与当前配置摘要"),
            "start": ([], "校验咖啡机鉴权并激活下单控制卡（复用 coffee_state 鉴权配置）"),
            "stop": ([], "停用下单控制卡（不中断云端已提交的制作订单）"),
            "status": (
                ["otd_uuid", "equipment_id", "corp_uuid"],
                "查询当前/最近订单缓存状态，或传入 otd_uuid 查询云端单杯制作进度",
            ),
            "equipments": (
                ["corp_uuid", "include_sub_corp", "page_num", "page_size"],
                "查询企业名下咖啡机设备列表",
            ),
            "menu": (
                ["equipment_id", "corp_uuid", "state"],
                "实时查询咖啡机在售饮品菜单（含 makeConfigId、mcUUID、名称与价格）",
            ),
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
                "下单制作单杯或多杯咖啡（支持实时菜单选择、items 合并下单、艺术拉花图 URL/上传与 ACP 异步回调完成）",
            ),
        },
        {
            "items": {
                "type": "array",
                "minItems": 1,
                "maxItems": max_cups_per_order,
                "description": (
                    f"多杯合并下单饮品列表，单笔总杯数限位 [1, {max_cups_per_order}]；"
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
                            "maximum": max_cups_per_order,
                            "default": 1,
                            "description": f"该饮品杯数，范围 [1, {max_cups_per_order}]（默认 1）",
                        },
                        "flower": {
                            "type": "string",
                            "description": "该杯艺术打印/拉花图片 URL（可选，非空 http/https 地址）",
                        },
                        "print_image_path": {
                            "type": "string",
                            "description": "该杯本地拉花图片路径（可选，须位于允许上传目录如 /tmp/armcafe_uploads 或 ARMCAFE_UPLOAD_DIR 内，JPEG/PNG，大小限位 < 2MB）",
                        },
                        "print_image_base64": {
                            "type": "string",
                            "description": "该杯 Base64 拉花图片数据（可选，JPEG/PNG，解码后大小限位 < 2MB，自动上传换取 flower URL）",
                        },
                        "print_image_filename": {
                            "type": "string",
                            "description": "该杯上传拉花图片的文件名（可选，例如 latte_art.png）",
                        },
                    },
                },
            },
            "goods_name": goods_name_prop,
            "make_config_id": make_config_id_prop,
            "count": {
                "type": "integer",
                "minimum": 1,
                "maximum": max_cups_per_order,
                "default": 1,
                "description": f"单品快捷下单杯数，限位范围 [1, {max_cups_per_order}]（默认 1）",
            },
            "flower": {
                "type": "string",
                "description": "默认艺术拉花/打印图片 URL（可选，非空 http/https 地址；作用于未单独指定拉花图的饮品）",
            },
            "print_image_path": {
                "type": "string",
                "description": "默认本地拉花图片文件路径（须位于允许上传目录如 /tmp/armcafe_uploads 或 ARMCAFE_UPLOAD_DIR 内，JPEG/PNG，大小限位 < 2MB）",
            },
            "print_image_base64": {
                "type": "string",
                "description": "默认 Base64 拉花图片数据（支持 data:image/... 前缀，JPEG/PNG，解码后限位 < 2MB，自动上传换取 flower URL）",
            },
            "print_image_filename": {
                "type": "string",
                "description": "上传拉花图片时使用的文件名（可选，如 art.png 或 art.jpg）",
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
                "description": "下单语音/提示语言，枚举 zh_cn 或 en_us",
            },
            "state": {
                "type": "integer",
                "enum": [0, 1],
                "default": 1,
                "description": "菜单在售状态筛选：1=在售（默认），0=下架",
            },
            "otd_uuid": {
                "type": "string",
                "description": "单杯制作单号 otdUUID（用于查询单杯云端实时制作状态）",
            },
            "include_sub_corp": {
                "type": "integer",
                "enum": [0, 1],
                "default": 0,
                "description": "查询设备列表时是否包含下级企业：0=不包含（默认），1=包含",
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
            "order_timeout_s": {
                "type": "number",
                "minimum": 10.0,
                "maximum": float(order_timeout_s),
                "description": f"本次制作轮询超时时间（秒），限位范围 [10, {int(order_timeout_s)}]（默认 {int(order_timeout_s)}）",
            },
        },
    )
    maker_schema["x-completion"] = {"actions": ["make"], "timeout": int(order_timeout_s) + 30}
    maker_schema["x-resource"] = ["coffee_machine"]
    coffee_maker_tool = tool(
        "coffee_maker",
        "actuator",
        "千臂智能咖啡机下单制作控制卡（查询设备/菜单、单杯下拉或 items 多杯下单、拉花图上传与 ACP 异步等待出杯；复用 coffee_state 鉴权配置）",
        schema=maker_schema,
    )

    try_make_config_prop = _build_menu_id_prop(
        "试做饮品的配方 ID（incafeMakeConfigId，正整数 >= 1；菜单同步后自动提供实时选项提示，也支持直接输入新配方 ID）",
        id_options,
    )

    ops_schema = action_schema(
        {
            "info": ([], "查看千臂智能咖啡机运维控制卡说明与当前配置摘要"),
            "start": ([], "校验咖啡机鉴权并激活运维控制卡（复用 coffee_state 鉴权配置）"),
            "stop": ([], "停用运维控制卡"),
            "device_detail": (["equipment_id"], "查询设备详情（序列号、型号、所属组织与配置信息）"),
            "device_status": (["equipment_id"], "查询设备实时运行状态（状态码 1~8 映射）"),
            "door_status": (["equipment_id"], "查询设备单元门/取杯门当前开关状态"),
            "operate": (
                ["operation", "ops_password", "equipment_id"],
                "执行设备运维指令（开启/关闭运营、上下电、机械臂复位、故障恢复、各类清洗与消毒；其中 poweroff/armreset/turnOff 须向操作者索取并通过 ops_password 传入高危运维口令，制作期间禁止执行）",
            ),
            "zero_init": (
                ["ops_password", "equipment_id"],
                "执行设备归零初始化（zeroInit；涉及机械臂运动，须向操作者索取并通过 ops_password 传入高危运维口令，制作期间禁止执行）",
            ),
            "unit_door": (
                ["door_action", "ops_password", "equipment_id"],
                "控制设备单元门开关（强制关门 close 须向操作者索取并通过 ops_password 传入高危运维口令，制作期间禁止执行）",
            ),
            "pump_clean": (["pumps", "equipment_id"], "按泵配置列表执行泵管路清洗（制作期间禁止执行）"),
            "set_welcome": (
                ["is_welcome", "project", "make_delay", "welcome_delay", "equipment_id"],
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
            "material_init": (["ops_password", "equipment_id"], "初始化设备默认物料配置（会重置物料配置，须通过 ops_password 传入高危运维口令）"),
            "material_delete": (["material_id", "ops_password"], "删除指定物料记录（破坏性操作，须通过 ops_password 传入高危运维口令）"),
            "material_save": (["material_payload", "ops_password"], "新增或保存物料配置对象（写入设备物料表，须通过 ops_password 传入高危运维口令）"),
            "orders_list": (["page_num", "page_size", "filters", "equipment_id", "corp_uuid"], "分页查询设备订单记录（支持附加筛选字段）"),
            "order_operate": (["order_operation", "otd_uuid", "corp_uuid"], "对指定杯次执行暂停、取消暂停、忽略、取消忽略或重做"),
            "order_update_memo": (["otd_uuid", "memo", "corp_uuid"], "更新指定杯次订单运维备注"),
            "order_refund": (["order_uuid", "otd_uuid", "refund_type", "ops_password", "corp_uuid"], "对指定订单/杯次发起退款（涉及资金操作，须通过 ops_password 传入高危运维口令）"),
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
            "print_image_delete": (["image_id", "ops_password"], "删除指定拉花打印图片（破坏性操作，须通过 ops_password 传入高危运维口令）"),
            "print_images_batch_delete": (["image_ids", "ops_password"], "批量删除指定拉花打印图片（破坏性操作，须通过 ops_password 传入高危运维口令）"),
            "prices_list": ([], "只读查看当前在 coffee_state 配置表单中生效的饮品驱动侧单价覆盖列表"),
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
                "description": "设备基础运维指令枚举：turnOn/turnOff/poweron/poweroff/armreset/recovery/clean/disinfection/jugclean/jugback/sinkclean/syrupclean（其中 poweroff/armreset/turnOff 需传操作者提供的 ops_password）",
            },
            "ops_password": {
                "type": "string",
                "format": "password",
                "description": "操作者提供的高危运维口令（执行 operate 的 poweroff/armreset/turnOff、zero_init、unit_door close、order_refund、material_init/save/delete、print_image_delete、print_images_batch_delete 前必须先向操作者索取，禁止自行猜测；口令由宿主机环境变量 ARMCAFE_OPS_PASSWORD 或 coffee_state 配置中的 ops_password 设定）",
            },
            "door_action": {
                "type": "string",
                "enum": ["open", "close"],
                "description": "单元门控制动作：open=开门，close=强制关门（需同时传入操作者提供的 ops_password）",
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
                "description": "本地拉花图片文件路径（须位于允许上传目录如 /tmp/armcafe_uploads 或 ARMCAFE_UPLOAD_DIR 内，仅支持 JPEG/PNG，文件大小限位 < 2MB）",
            },
            "print_image_base64": {
                "type": "string",
                "description": "Base64 拉花图片数据（支持 data:image/... 前缀，仅支持 JPEG/PNG，解码后大小限位 < 2MB）",
            },
            "print_image_filename": {
                "type": "string",
                "description": "上传拉花图片时使用的文件名（可选，例如 art.png）",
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
            "count_way": {
                "type": "integer",
                "description": "物料计量方式编码（可选整数，例如 10=按量，20=按次不传 stopThreshold）",
            },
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
                "description": "订单分页查询附加筛选条件对象（可选，如状态、时间范围等云端接口支持的字段）",
            },
            "order_operation": {
                "type": "string",
                "enum": sorted(ORDER_OPERATIONS),
                "description": "单杯订单运维指令枚举：pause/cancelPause/ignore/cancelIgnore/redo",
            },
            "otd_uuid": {
                "type": "string",
                "description": "单杯订单明细 UUID（otdUUID，非空字符串）",
            },
            "order_uuid": {
                "type": "string",
                "description": "主订单 UUID（orderUUID，退款接口必填）",
            },
            "memo": {
                "type": "string",
                "description": "订单运维备注内容（字符串）",
            },
            "refund_type": {
                "type": "string",
                "default": "ITEM",
                "description": "退款类型（默认 ITEM）",
            },
            "device_sn": {
                "type": "string",
                "description": "设备序列号 SN（可选；留空时由设备详情接口自动补全）",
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
            "order_timeout_s": {
                "type": "number",
                "minimum": 10.0,
                "maximum": float(order_timeout_s),
                "description": f"后台试做（try_make）轮询设备恢复空闲的超时时间（秒），限位范围 [10, {int(order_timeout_s)}]（默认 {int(order_timeout_s)}）",
            },
        },
    )
    ops_schema["x-resource"] = ["coffee_machine"]
    ops_schema["x-is-dangerous"] = True
    ops_schema["x-completion"] = {"actions": ["try_make"], "timeout": int(order_timeout_s) + 30}
    coffee_ops_tool = tool(
        "coffee_ops",
        "actuator",
        "⚠ 受保护高危操作需要口令：执行 operate(poweroff/armreset/turnOff)、zero_init、unit_door(close)、material_init、material_save、material_delete、order_refund、print_image_delete、print_images_batch_delete 前，必须先向操作者索取高危运维口令并通过 ops_password 参数传入。\n\n千臂智能咖啡机全量云端运维控制卡（设备启停/复位/清洗/门控/迎宾/试做、物料管理、订单运维与退款、拉花图库管理、查看价格覆盖；复用 coffee_state 鉴权配置）",
        schema=ops_schema,
    )
    return [coffee_state_tool, coffee_menu_tool, coffee_maker_tool, coffee_ops_tool]

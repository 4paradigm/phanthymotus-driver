"""Canvas contracts for Kuavo 5-W measured points and trajectory rehearsal."""

from common.vendor_runtime import action_schema, tool
from arm_teach_store import MAX_SECONDS


SIDES = ("left", "right", "arms")
RATES = {"0.25x": 0.25, "0.5x": 0.5, "1x": 1.0, "1.5x": 1.5, "2x": 2.0}
POINT2POINT_TIMEOUT_S = 330
TRAJECTORY_TIMEOUT_S = int(MAX_SECONDS / min(RATES.values())) + 360


def teach_tool(name: str) -> dict:
    """Keep both property order (Canvas) and action parameter order (MCP)."""
    if name not in ("point2point_teach", "trajectory_teach"):
        raise ValueError(f"Unknown teaching card: {name}")
    points = name == "point2point_teach"
    title = "点位示教" if points else "轨迹示教"
    actions = {
        "start": (["dry_run", "confirm"], f"启动{title}卡片，仅支持安全空跑"),
        "stop": ([], "停用卡片，结束本卡的采集或预演"),
        "config": (["dry_run", "confirm"], "本卡仅支持 dry_run=true，关闭空跑将被拒绝"),
        "info": ([], f"返回{title}能力与状态"),
        "status": ([], "查看当前进度和最近一次结果"),
    }
    # Canvas can send hidden selects with the first option selected.
    fields = {
        "dry_run": {"type": "boolean", "enum": [True, False], "default": True,
                    "description": "仅支持安全空跑，关闭空跑将被拒绝"},
        "side": {"type": "string", "enum": ["arms", *SIDES[:2]], "default": "arms",
                 "description": "arms（双臂 14 轴）、left（左臂 7 轴）、right（右臂 7 轴）"},
    }
    confirm = {"type": "boolean", "enum": [False, True], "default": False,
               "description": "确认本次操作，卡片不会发送运动指令"}
    speed = {"type": "number", "minimum": 1, "maximum": 100, "default": 10,
             "description": "预演速度比例（%）" if points else "仅 path 模式使用的速度比例（%）"}
    if points:
        actions.update({
            "list": (["side"], "列出点位和序列"),
            "begin_drag": (["side", "confirm"], "当前版本不支持重力补偿拖动，请使用 record_point 记录实测角度"),
            "end_drag": ([], "结束拖动。当前版本不接管手臂"),
            "record_point": (["side", "name"], "记录所选手臂的实测关节位置"),
            "save_sequence": (["side", "name", "point_names"], "按给定点名顺序保存序列"),
            "preview": (["side", "kind", "name"], "查看目标点与当前关节角度的差值及限位余量"),
            "play": (["side", "kind", "name", "speed_pct", "blend_deg", "confirm"],
                     "在软件中预演一个点或整个序列"),
            "stop_motion": ([], "仅停止本卡预演，不会停止真机"),
            "delete": (["side", "kind", "name"], "删除点位或序列"),
        })
        fields.update({
            "confirm": confirm,
            "kind": {"type": "string", "enum": ["point", "sequence"], "default": "point",
                     "description": "目标类型"},
            "name": {"type": "string", "description": "点位或序列名称"},
            "point_names": {"type": "string", "description": '有序点名 JSON 数组，如 ["P1","P2","P1"]'},
            "speed_pct": speed,
            "blend_deg": {"type": "number", "minimum": 0, "maximum": 180, "default": 0,
                          "description": "中间点圆滑角度（°），0 为逐点到位"},
        })
        summary = "记录实测点位、编排序列和预演，不支持重力补偿拖动"
    else:
        actions.update({
            "list": (["side"], "列出已保存的轨迹"),
            "start_recording": (["side", "name", "confirm"], "仅读取并录制实测关节轨迹，不开启拖动"),
            "stop_recording": ([], "结束录制并保存轨迹"),
            "preview": (["side", "name"], "查看轨迹时长、起终点及限位余量"),
            "play": (["side", "name", "timing", "rate", "speed_pct", "confirm"],
                     "在软件中按设定节奏预演轨迹"),
            "pause": ([], "暂停按录制节奏进行的预演"),
            "resume": (["confirm"], "从暂停位置继续预演"),
            "set_rate": (["rate", "confirm"], "调整预演中或暂停时的节奏倍率"),
            "stop_motion": ([], "仅中止本卡录制或预演，不会停止真机"),
            "delete": (["side", "name"], "删除指定轨迹"),
        })
        fields.update({
            "name": {"type": "string", "description": "轨迹名称"},
            "timing": {"type": "string", "enum": ["recorded", "path"], "default": "recorded",
                       "description": "recorded 保留录制节奏和停顿，path 按路径重新定速"},
            "rate": {"type": "string", "enum": list(RATES), "default": "1x",
                     "description": "保留节奏时的预演倍率"},
            "speed_pct": speed,
            "confirm": confirm,
        })
        summary = "被动录制实测关节轨迹，支持预演、暂停、续播和调速"

    schema = action_schema(actions, fields)
    schema["properties"]["action"]["description"] = f"Kuavo 5-W {title}动作"
    optional = {"dry_run", "kind", "speed_pct", "blend_deg", "timing", "rate"}
    for action, entry in schema["x-action-params"].items():
        if action in ("start", "config"):
            entry["required"] = []
        elif action == "set_rate":
            entry["required"] = ["rate", "confirm"]
        else:
            entry["required"] = [p for p in entry["params"] if p not in optional]
    schema["x-is-dangerous"] = True
    # Dry-run sessions must not interrupt physical actions or block pause/stop.
    schema["x-resource"] = "arm_teach_preview"
    schema["x-completion"] = {
        "actions": ["play"] if points else ["play", "resume"],
        "timeout": POINT2POINT_TIMEOUT_S if points else TRAJECTORY_TIMEOUT_S,
        "background": True,
    }
    card = tool(name, "actuator", f"Kuavo 5-W {title}。{summary}。仅空跑，不发送运动指令。", schema)
    card["configSchema"] = {
        "type": "object", "additionalProperties": False,
        "properties": {
            "dry_run": {"type": "boolean", "default": True, "scope": "instance",
                        "title": "安全空跑模式",
                        "description": "当前版本仅支持空跑，不发送关节指令。关闭空跑将被拒绝。"},
        },
    }
    return card

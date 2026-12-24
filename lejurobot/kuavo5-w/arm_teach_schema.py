"""Canvas contracts for Kuavo 5-W measured points and trajectory playback."""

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
    mode = "默认软件空跑。仅当 start 或 config 显式传入 dry_run=false 和 confirm=true 时才允许本卡真机回放"
    stop = "仅停止本卡指令流或预演，不确认机器人已物理停止" if points else (
        "仅中止本卡录制、指令流或预演，不确认机器人已物理停止")
    actions = {
        "start": (["dry_run", "confirm"], f"启动{title}卡片。{mode}"),
        "stop": ([], f"停用卡片。{stop}"),
        "config": (["dry_run", "confirm"], mode),
        "info": ([], f"查看{title}能力、手拖可用性和只读重力负载估计。live_ready 仅表示回放条件"),
        "status": ([], "查看当前进度和最近一次结果"),
    }
    # Canvas can send hidden selects with the first option selected.
    fields = {
        "dry_run": {"type": "boolean", "enum": [True, False], "default": True,
                    "description": mode},
        "side": {"type": "string", "enum": ["arms", *SIDES[:2]], "default": "arms",
                 "description": "arms（双臂 14 轴）、left（左臂 7 轴）、right（右臂 7 轴）"},
    }
    confirm = {"type": "boolean", "enum": [False, True], "default": False,
               "description": "仅确认本次操作。真机回放前请核对所选手臂、运动路径与工作空间"}
    speed = {"type": "number", "minimum": 1, "maximum": 100, "default": 10,
             "description": "点位或序列回放速度比例（%）" if points else "仅 path 模式使用的速度比例（%）"}
    if points:
        actions.update({
            "list": (["side"], "列出点位和序列"),
            "begin_drag": (["side", "confirm"], "手拖需要控制器支持。当前不可用，请勿扳动机械臂"),
            "end_drag": ([], "当前没有可退出的手拖模式"),
            "record_point": (["side", "name"], "只读取当前关节角度，不会释放机械臂"),
            "save_sequence": (["side", "name", "point_names"], "按给定点名顺序保存序列"),
            "preview": (["side", "kind", "name"], "查看目标点与当前关节角度的差值及限位余量"),
            "play": (["side", "kind", "name", "speed_pct", "blend_deg", "confirm"],
                     "按 speed_pct 回放一个点或整个序列，每次需 confirm=true"),
            "stop_motion": ([], stop),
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
        summary = "记录实测点位、编排序列和回放。每次 play 需 confirm=true"
    else:
        actions.update({
            "list": (["side"], "列出已保存的轨迹"),
            "start_recording": (["side", "name", "confirm"], "仅采集关节反馈，不会释放机械臂。每次需 confirm=true"),
            "stop_recording": ([], "结束录制并保存轨迹"),
            "preview": (["side", "name"], "查看时长、起终点、限位余量及真机可用倍率 allowed_rates"),
            "play": (["side", "name", "timing", "rate", "speed_pct", "confirm"],
                     "先移至起点，再按录制节奏或路径回放，每次需 confirm=true"),
            "pause": ([], "暂停按录制节奏进行的回放"),
            "resume": (["confirm"], "从暂停位置继续回放，每次需 confirm=true"),
            "set_rate": (["rate", "confirm"], "在回放或暂停时调整录制节奏倍率，每次需 confirm=true"),
            "stop_motion": ([], stop),
            "delete": (["side", "name"], "删除指定轨迹"),
        })
        fields.update({
            "name": {"type": "string", "description": "轨迹名称"},
            "timing": {"type": "string", "enum": ["recorded", "path"], "default": "recorded",
                       "description": "recorded 保留录制节奏和停顿，path 按路径重新定速"},
            "rate": {"type": "string", "enum": list(RATES), "default": "1x",
                     "description": "仅 recorded 模式使用。真机倍率须选自 preview.allowed_rates"},
            "speed_pct": speed,
            "confirm": confirm,
        })
        summary = ("被动录制实测关节轨迹。每次 start_recording、play、resume、set_rate 均需 confirm=true。"
                   "真机 recorded 倍率须选自 preview.allowed_rates，path 按 speed_pct 定速")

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
    # The controller accepts one 14-joint command even for a single-arm target.
    schema["x-resource"] = ["arm_l", "arm_r"]
    schema["x-hooks"] = {
        "on_interrupt_motion": {"action": "stop_motion"},
        "on_interrupt_all": {"action": "stop_motion"},
    }
    schema["x-completion"] = {
        "actions": ["play"] if points else ["play", "resume"],
        "timeout": POINT2POINT_TIMEOUT_S if points else TRAJECTORY_TIMEOUT_S,
        "background": True,
    }
    card = tool(name, "actuator", f"Kuavo 5-W {title}。{summary}。不支持重力补偿拖动。{mode}。"
                "真机回放要求启用 arm 且 BaseArm 已就绪。", schema)
    card["configSchema"] = {
        "type": "object", "additionalProperties": False,
        "properties": {
            "dry_run": {"type": "boolean", "default": True, "scope": "instance",
                        "title": "安全空跑模式",
                        "description": mode},
        },
    }
    return card

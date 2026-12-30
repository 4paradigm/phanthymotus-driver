"""Agent-facing T800 arm actions and bounded, unit-normalized planner inputs."""
from __future__ import annotations

import json
from dataclasses import dataclass

import numpy as np


PARTS = ("arm_l", "arm_r")
WRISTS = ("LINK_WRIST_END_L", "LINK_WRIST_END_R")
SHAPES = ("circle", "square", "triangle", "heart", "figure8", "custom", "hold")
SIZE_CM = (2, 30)
SPEED_SCALE = (.5, 4.)
MAX_SECONDS = 100
_DRAW = ("left", "right", "left_outline", "right_outline", "size_cm", "left_size_cm", "right_size_cm")
_PATH = ("points_cm", "origin")
_SHARED = ("speed_scale", "laps", "preview")
_METADATA = ("_tool_name", "_trace_id", "instance_id", "concurrent")
_MAX_TEXT = 4096


def _point_schema(rows, cols, low, high, description):
    return {
        "description": description,
        "anyOf": [
            {"type": "array", "minItems": rows[0], "maxItems": rows[1],
             "items": {"type": "array", "minItems": cols, "maxItems": cols,
                       "items": {"type": "number", "minimum": low, "maximum": high}}},
            {"type": "string", "maxLength": _MAX_TEXT, "description": "仅兼容画布文本框粘贴的 JSON 数组"},
        ],
    }


def add_tools(tool):
    """Extend the existing stream tool without exposing operator takeover to the agent."""
    takeover = "Confirm Takeover of Both Arms (Real Robot)"
    tool["title"] = "T800 Arm Servo"
    tool["description"] += (
        "独立 IK 模式下，先用 get_pose 核对状态。根据用户指令一次调用 draw 或 follow_path，双臂同步，勿拆成两次。"
        "单手画图时另一手明确传 hold。真机接管仅限现场人员操作。空跑和预览不代表真机运动。"
        "失败时报告原因，不自动重试、恢复或切换模式。")
    tool["topic_in"].append({"format": "sensor/skeleton", "desc": "可选，本机 joints。与外部 control/joint 二选一"})
    gear = {
        "type": "boolean", "default": False, "title": "真机运动使能",
        "description": f"独立 IK 默认空跑。启动前保存 Yes，每次启动后由操作者在卡片选择「{takeover}」并执行。",
    }
    tool["configSchema"] = {"type": "object", "properties": {"enable_motion": gear}}
    schema = tool["inputSchema"]
    props = schema["properties"]
    size = {"type": "number", "minimum": SIZE_CM[0], "maximum": SIZE_CM[1]}
    props.update({
        "enable_motion": {k: v for k, v in gear.items() if k != "default"},
        "left": {"type": "string", "enum": list(SHAPES), "default": "circle", "description": "左臂图形"},
        # The canvas uses the first option even when a default is set.
        "right": {"type": "string", "enum": ["square", *(s for s in SHAPES if s != "square")],
                  "default": "square", "description": "右臂图形"},
        "left_outline": _point_schema((3, 16), 2, 0, 1, "仅左手 custom 时填，依次给出 [向内,向上] 顶点"),
        "right_outline": _point_schema((3, 16), 2, 0, 1, "仅右手 custom 时填，依次给出 [向内,向上] 顶点"),
        "size_cm": {**size, "default": 8, "description": "共用尺寸，厘米。圆填直径，方填边长，其他图形填外框长边"},
        "left_size_cm": {**size, "description": "覆盖左臂的 size_cm"},
        "right_size_cm": {**size, "description": "覆盖右臂的 size_cm"},
        "speed_scale": {
            "type": "number", "minimum": SPEED_SCALE[0], "maximum": SPEED_SCALE[1], "default": 1.,
            "description": (
                f"双臂同步，{SPEED_SCALE[0]:g}–{SPEED_SCALE[1]:g} 倍连续可调。半速填 0.5，快 25% 填 1.25，"
                "三倍半填 3.5，四倍速填 4。绘图或路径目标时长为同一动作的 1 倍时长除以倍速，准备阶段时长不变。"),
        },
        "laps": {"type": "integer", "minimum": 1, "maximum": 5,
                 "description": "圈数，draw 默认 3，follow_path 默认 1，开放路径仅 1 圈"},
        "points_cm": _point_schema((2, 25), 6, -15, 15,
                                   "每行 [左x,左y,左z,右x,右y,右z]，相对各自起点的厘米偏移，非逐步累加。"
                                   "首行六个零，各腕距起点不超过 15 厘米"),
        "origin": {"type": "string", "enum": ["current", "ready"], "default": "current",
                   "description": "current 从实测姿态开始。ready 先将双臂抬至准备位"},
        "preview": {"type": "boolean", "default": False, "description": "只规划检查，不下发动作"},
    })
    actions = props["action"]["enum"]
    actions[:0] = ["get_pose", "draw", "follow_path"]
    actions.extend(["config", "interrupt", "confirm_takeover"])
    props["action"]["oneOf"] = [
        {"const": name, "title": takeover if name == "confirm_takeover" else name} for name in actions
    ]
    timing = (
        "仅预览时传 preview=true。检查 speed_limited，若限速则告知用户计划倍速 planned_speed_scale "
        "和预计总时长 duration_s，闭合轨迹另报单圈时长 lap_duration_s。")
    # Only x-action-params entries become agent tools. Keep gear and takeover manual.
    schema["x-action-params"].update({
        "info": {"params": [], "readOnly": True, "description": "查看运行模式和接管状态"},
        "get_pose": {"params": [], "readOnly": True,
                     "description": "查看两侧 wrist_end 实测位置、关节角、接管状态和当前动作"},
        "draw": {
            "params": [*_DRAW, *_SHARED], "readOnly": False,
            "description": (
                "在身前竖直面用腕端画图。默认左手 circle 圆、右手 square 直角正方形，8 厘米同步画 3 圈。"
                "也可选 triangle 三角、heart 爱心、figure8 八字。单手画图将另一手设为 hold，保持实测关节角。"
                "其他闭合图形选 custom，生成对应 left_outline 或 right_outline 数组，按比例缩放并自动闭合。"
                "每点为 0 到 1 的 [向内,向上]，例如菱形 [[0,0.5],[0.5,1],[1,0.5],[0.5,0]]。"
                "例如只让右手画边长 12 厘米的方形，半速两圈，传 left=hold、right=square、size_cm=12、"
                "speed_scale=0.5、laps=2。左右大小不同时分别传 left_size_cm 和 right_size_cm。"
                f"准备和所有圈数一次完成，整段限 {MAX_SECONDS} 秒。不要擅自改变尺寸、倍速或圈数。"
                + timing),
        },
        "follow_path": {
            "params": [*_PATH, *_SHARED], "required": ["points_cm"],
            "description": (
                "按用户指令规划两侧腕端连续路径，一次传完整二维数组。LINK_WAIST_YAW 系 +x 前、+y 左、+z 上。"
                "每行一对同步控制点，未移动的手填三个零。闭合路径末行回零。例如只让左腕上移 2 厘米，"
                "传 [[0,0,0,0,0,0],[0,0,2,0,0,0]]。用户要求先抬起双臂时可指定 origin=ready。"
                + timing),
        },
    })
    schema["x-completion"] = {"actions": ["draw", "follow_path"], "timeout": 120}
    schema["x-hooks"]["on_interrupt_all"] = {"action": "interrupt"}


@dataclass(frozen=True)
class MotionRequest:
    names: tuple[str, str]
    sizes_cm: tuple[float, float]
    outlines: tuple[np.ndarray | None, np.ndarray | None]
    points: np.ndarray | None
    origin: str
    laps: int
    speed_scale: float
    cyclic: bool


def _points(raw, field, rows, cols, low, high):
    if isinstance(raw, str):
        if len(raw) > _MAX_TEXT:
            raise ValueError(f"{field} too long")
        try:
            raw = json.loads(raw)
        except (ValueError, RecursionError) as exc:
            raise ValueError(f"{field} must be a JSON array") from exc
    if not isinstance(raw, list) or not rows[0] <= len(raw) <= rows[1]:
        raise ValueError(f"{field} needs {rows[0]}..{rows[1]} rows")
    for row in raw:
        if (not isinstance(row, list) or len(row) != cols
                or any(type(v) not in (int, float) or not low <= v <= high for v in row)):
            raise ValueError(f"each {field} row needs {cols} finite numbers in [{low}, {high}]")
    return np.array(raw, dtype=float)


def _outline(name, raw, field):
    if name not in SHAPES:
        raise ValueError(f"unknown shape {name!r}")
    if name != "custom":
        if raw is not None and raw != "":
            raise ValueError(f"use custom for the hand with {field}")
        return None
    points = _points(raw, field, (3, 16), 2, 0, 1)
    if np.array_equal(points[0], points[-1]):
        points = points[:-1]
    points -= points.min(axis=0)
    span = points.max()
    if span < 1e-6 or np.linalg.matrix_rank(points - points[0]) < 2:
        raise ValueError(f"{field} needs three non-collinear vertices")
    points /= span
    if np.any(np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1) < 1e-6):
        raise ValueError(f"remove repeated adjacent {field} vertices")
    return points


def _bounded(value, key, bounds):
    if type(value) not in (int, float) or not bounds[0] <= value <= bounds[1]:
        raise ValueError(f"{key} must be {bounds[0]}..{bounds[1]}")
    return float(value)


def request(action, args):
    """Validate both arms before planning. Preserve all path waypoints, including closure."""
    if action not in ("draw", "follow_path") or not isinstance(args, dict):
        raise ValueError("expected draw or follow_path arguments")
    fields = _DRAW if action == "draw" else _PATH
    unexpected = set(args).difference(fields, _SHARED, _METADATA)
    if "_trace_id" not in args and (args.get("instance_id") or args.get("_tool_name") == "arm_servo"):
        # Canvas clicks can include hidden fields. Never change the binding or gear.
        unexpected.difference_update(_DRAW, _PATH, ("input_topic",))
        if args.get("confirm") is False:
            unexpected.discard("confirm")
    if unexpected or type(args.get("preview", False)) is not bool:
        raise ValueError("unexpected arguments or non-boolean preview")
    laps = args.get("laps", 3 if action == "draw" else 1)
    if type(laps) is not int or not 1 <= laps <= 5:
        raise ValueError("laps must be an integer from 1 to 5")
    speed = _bounded(args.get("speed_scale", 1.), "speed_scale", SPEED_SCALE)
    if action == "draw":
        names = args.get("left", "circle"), args.get("right", "square")
        if names == ("hold", "hold"):
            raise ValueError("draw requires at least one moving arm")
        size = _bounded(args.get("size_cm", 8), "size_cm", SIZE_CM)
        left = _bounded(args.get("left_size_cm", size), "left_size_cm", SIZE_CM)
        right = _bounded(args.get("right_size_cm", size), "right_size_cm", SIZE_CM)
        outlines = (_outline(names[0], args.get("left_outline"), "left_outline"),
                    _outline(names[1], args.get("right_outline"), "right_outline"))
        return MotionRequest(names, (left, right), outlines, None, "ready", laps, speed, True)

    points = _points(args.get("points_cm"), "points_cm", (2, 25), 6, -15, 15).reshape(-1, 2, 3) / 100
    if np.any(points[0]) or np.any(np.linalg.norm(points, axis=2) > .15):
        raise ValueError("start at six zeros, keep each wrist within 15 cm of its origin")
    distances = np.linalg.norm(np.diff(points, axis=0), axis=2).max(axis=1)
    if not np.all(distances) or np.ceil(distances / .015).sum() > 60:
        raise ValueError("remove repeated points or shorten the path")
    cyclic = not np.any(points[-1])
    origin = args.get("origin", "current")
    if origin not in ("current", "ready") or (not cyclic and laps != 1):
        raise ValueError("use current/ready origin and only repeat closed paths")
    return MotionRequest(("path", "path"), (0., 0.), (None, None), points, origin, laps, speed, cyclic)

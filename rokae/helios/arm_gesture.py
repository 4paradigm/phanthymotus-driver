"""Helios single-arm gestures backed by robot-specific taught waypoints."""

from contextlib import closing
import json
from pathlib import Path
import sqlite3

from common.vendor_runtime import tool

from .arm_teach import TeachingCard
from .joint_move import finite
from .teach_store import TeachEntryNotFound, TeachStore


SIDES = ("left", "right")
PRESETS_PATH = Path(__file__).with_name("resource") / "arm_gesture_presets.json"
GESTURES = {
    "welcome": (["side", "cycles", "speed_pct", "confirm"], "单臂挥手指定次数，结束后回正"),
    "raise": (["side", "speed_pct", "confirm"], "单臂举手后回正"),
    "reset": (["side", "speed_pct", "confirm"], "将所选手臂移动到已示教的中性点"),
}
ACTIONS = {
    **GESTURES,
    "cancel": ([], "停止本卡的当前动作并确认规划器停止"),
    "status": ([], "查看当前动作或最近一次结果"),
}


def gesture_entry(action):
    return ("point" if action == "reset" else "sequence", f"arm_gesture_{action}")


def validate_points(action, points):
    minimum = {"welcome": 5, "raise": 3, "reset": 1}[action]
    if not isinstance(points, list) or len(points) < minimum or (action == "reset" and len(points) != 1):
        raise ValueError(f"{action} 需要至少 {minimum} 个示教点，reset 只接受一个回正点")
    for point in points:
        if not isinstance(point, dict) or not isinstance(point.get("name"), str) or not point["name"].strip():
            raise ValueError("每个示教点都需要点名")
        angles = point.get("joints_deg")
        if not isinstance(angles, list) or len(angles) != 7 or not all(map(finite, angles)):
            raise ValueError("示教点必须包含七个有限关节角，请重新示教")
    return points


def export_presets(database):
    """Read just the gesture entries from one consistent, read-only snapshot."""
    uri = Path(database).resolve().as_uri() + "?mode=ro"
    with closing(sqlite3.connect(uri, uri=True)) as db:
        db.execute("BEGIN")
        return {
            side: {
                action: validate_points(action, TeachStore.read_points(db, side, *gesture_entry(action)))
                for action in GESTURES
            }
            for side in SIDES
        }


class ArmGesture(TeachingCard):
    PREFIX = "arm_gesture"
    ASYNC_ACTIONS = tuple(GESTURES)

    def get_tool(self):
        properties = {
            "side": {"type": "string", "enum": list(SIDES), "default": "right",
                     "description": "选择一条手臂"},
            "cycles": {"type": "integer", "minimum": 1, "maximum": 5, "default": 2,
                       "description": "挥手摆动次数"},
            "speed_pct": {"type": "number", "minimum": 1, "maximum": 100, "default": 5,
                          "description": "珞石控制器速度比例（%）"},
            "confirm": {"type": "boolean", "default": False,
                        "description": "确认选臂及已示教路径可以执行"},
        }
        schema = self.schema(ACTIONS, properties, optional=("side", "cycles", "speed_pct"))
        schema["x-completion"]["actions"] = list(self.ASYNC_ACTIONS)
        for hook in schema["x-hooks"].values():
            hook["action"] = "cancel"
        return tool(self.PREFIX, "actuator", "Helios 单臂挥手、举手和回正。优先使用本机示教点位，其次使用镜像预设。", schema)

    def gesture_points(self, side, action):
        try:
            return self.store.get(side, *gesture_entry(action))
        except TeachEntryNotFound:
            if not PRESETS_PATH.is_file():
                raise
            presets = json.loads(PRESETS_PATH.read_text(encoding="utf-8"))
            points = presets.get(side, {}).get(action)
            if points is None:
                raise
            return points

    def dispatch(self, action, args):
        common = self._common_dispatch(action)
        if common is not None:
            return common
        if action in ("cancel", "stop"):
            return self.end()
        if action not in GESTURES:
            raise ValueError(f"未知手臂语义动作 {action}")
        if args.get("confirm") is not True:
            raise ValueError("手臂动作需要显式确认 confirm=true")
        side = args.get("side", "right")
        if side not in SIDES:
            raise ValueError("请选择 left 或 right")
        speed = args.get("speed_pct", 5)
        if not finite(speed) or not 1 <= speed <= 100:
            raise ValueError("speed_pct 须在 1 至 100 之间")
        cycles = args.get("cycles", 2) if action == "welcome" else 1
        if type(cycles) is not int or not 1 <= cycles <= 5:
            raise ValueError("cycles 须为 1 至 5 的整数")
        points = validate_points(action, self.gesture_points(side, action))
        if action == "welcome":
            points = points[:1] + points[1:-2] * cycles + points[-2:]

        async def play(session, report):
            return await session.move_path(points, speed, 0, self.cancelled, report)

        return self.launch(action, side, play)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="从点位示教数据库导出左右臂的手势预设 JSON")
    parser.add_argument("database", type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps(export_presets(args.database), ensure_ascii=False, indent=2, allow_nan=False))
    except (sqlite3.Error, ValueError) as exc:
        parser.error(str(exc))

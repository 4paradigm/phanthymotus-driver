"""Helios single-arm gestures backed by robot-specific taught waypoints."""

from contextlib import closing
import json
import math
import os
from pathlib import Path
import sqlite3

from common.vendor_runtime import tool

from .arm_teach import TeachingCard, number
from .joint_move import finite
from .teach_inex import PART, PLAY_TIMEOUT
from .teach_store import TeachEntryNotFound, TeachStore


PRESETS_PATH = Path(__file__).with_name("resource") / "arm_gesture_presets.json"
DEFAULT_SPEED_PCT = 5
MIN_SPEED_PCT = 1
MAX_SPEED_PCT = 100
PRESET_MAX_SPEED_PCT = 5
PRESET_RESET_TOLERANCE_DEG = 0.05
DEFAULT_CYCLES = 2
MAX_CYCLES = 5
MIN_REPEATING_POINTS = 5
# Budget one nominal wave path per PLAY_TIMEOUT. Eleven paths leave room for
# session setup and the terminal receipt within Agent Core's 3600-second limit.
MAX_PLAYBACK_WINDOWS = 11
MAX_GESTURE_WAYPOINTS = MAX_PLAYBACK_WINDOWS * MIN_REPEATING_POINTS
SINGLE_PASS_PARAMS = ["side", "speed_pct", "confirm"]
REPEATING_PARAMS = ["side", "cycles", "speed_pct", "confirm"]
ADDITIONAL_GESTURES = {
    "clarify": (REPEATING_PARAMS, "单臂前伸并小幅展开，结束后回正"),
    "salute": (SINGLE_PASS_PARAMS, "单臂做出敬礼姿态，结束后回正"),
    "shake_hands": (REPEATING_PARAMS, "单臂前伸轻摆，示意握手后回正"),
    "high_five": (SINGLE_PASS_PARAMS, "单臂做出击掌示意姿态，结束后回正"),
}
GESTURES = {
    "welcome": (REPEATING_PARAMS, "单臂挥手指定次数，结束后回正"),
    "raise": (SINGLE_PASS_PARAMS, "单臂举手后回正"),
    "reset": (SINGLE_PASS_PARAMS, "将所选手臂移动到已示教的中性点"),
    **ADDITIONAL_GESTURES,
}
ACTIONS = {
    **GESTURES,
    "cancel": ([], "停止本卡的当前动作并确认规划器停止"),
    "status": ([], "查看当前动作或最近一次结果"),
}


def gesture_entry(action):
    return ("point" if action == "reset" else "sequence", f"arm_gesture_{action}")


def validate_points(action, points):
    params, _ = GESTURES[action]
    minimum = 1 if action == "reset" else 3
    if "cycles" in params:
        minimum = MIN_REPEATING_POINTS
    if not isinstance(points, list) or len(points) < minimum or (action == "reset" and len(points) != 1):
        raise ValueError(f"{action} 需要至少 {minimum} 个示教点，reset 只接受一个回正点")
    for point in points:
        if not isinstance(point, dict) or not isinstance(point.get("name"), str) or not point["name"].strip():
            raise ValueError("每个示教点都需要点名")
        angles = point.get("joints_deg")
        if not isinstance(angles, list) or len(angles) != 7 or not all(map(finite, angles)):
            raise ValueError("示教点必须包含七个有限关节角，请重新示教")
    if action in ADDITIONAL_GESTURES and points[-1]["name"] != gesture_entry("reset")[1]:
        raise ValueError(f"arm_gesture_{action} 序列须以同侧 arm_gesture_reset 结束")
    return points


def export_presets(database):
    """Read just the gesture entries from one consistent, read-only snapshot."""
    uri = Path(database).resolve().as_uri() + "?mode=ro"
    with closing(sqlite3.connect(uri, uri=True)) as db:
        db.execute("BEGIN")
        presets = {}
        for side in PART:
            gestures = {}
            for action in GESTURES:
                try:
                    points = TeachStore.read_points(db, side, *gesture_entry(action))
                except TeachEntryNotFound:
                    if action not in ADDITIONAL_GESTURES:
                        raise
                    continue
                gestures[action] = validate_points(action, points)
            presets[side] = gestures
        return presets


class ArmGesture(TeachingCard):
    PREFIX = "arm_gesture"
    ASYNC_ACTIONS = tuple(GESTURES)
    CANCEL_ACTION = "cancel"
    IDLE_CANCEL_MESSAGE = "本卡当前没有正在执行的手势"

    def __init__(self, config, **kwargs):
        super().__init__(config, **kwargs)
        self.presets_enabled = os.getenv("HELIOS_ARM_GESTURE_PRESETS_ENABLED") == "1"

    def get_tool(self):
        properties = {
            "side": {"type": "string", "enum": list(PART),
                     "description": "选择一条手臂"},
            "cycles": {"type": "integer", "minimum": 1, "maximum": MAX_CYCLES, "default": DEFAULT_CYCLES,
                       "description": "挥手、讲解或握手示意的循环次数"},
            "speed_pct": {"type": "number", "minimum": MIN_SPEED_PCT, "maximum": MAX_SPEED_PCT,
                          "default": DEFAULT_SPEED_PCT,
                          "description": f"珞石控制器速度比例（%），镜像预设最高 {PRESET_MAX_SPEED_PCT}%"},
            "confirm": {"type": "boolean", "default": False,
                        "description": "确认选臂及已示教路径可以执行"},
        }
        schema = self.schema(ACTIONS, properties, optional=("cycles", "speed_pct"),
                             timeout=PLAY_TIMEOUT * MAX_PLAYBACK_WINDOWS + 30)
        return tool(self.PREFIX, "actuator",
                    "Helios 单臂挥手、举手、讲解、敬礼、握手示意、击掌示意和回正。"
                    "优先使用本机示教点位，启用后可用镜像预设。", schema)

    def gesture_points(self, side, action):
        with closing(self.store.connect()) as db:
            # Keep the action lookup and any preset reset check on the same snapshot.
            db.execute("BEGIN")
            source = "local"
            try:
                points = self.store.read_points(db, side, *gesture_entry(action))
            except TeachEntryNotFound as exc:
                if not self.presets_enabled:
                    if action in ADDITIONAL_GESTURES:
                        raise
                    raise TeachEntryNotFound(f"{exc}；镜像预设未启用，请示教或确认本机配置后启用预设") from exc
                if not PRESETS_PATH.is_file():
                    raise
                presets = json.loads(PRESETS_PATH.read_text(encoding="utf-8"))
                points = presets.get(side, {}).get(action)
                if points is None:
                    raise
                source = "preset"
            points = validate_points(action, points)
            if source == "preset" and action != "reset":
                self.check_preset_reset(db, side, action, points[-1])
            return points, source

    def check_preset_reset(self, db, side, action, final_point):
        try:
            points = self.store.read_points(db, side, *gesture_entry("reset"))
        except TeachEntryNotFound:
            return
        reset = validate_points("reset", points)[0]
        difference = max(abs(a - b) for a, b in zip(final_point["joints_deg"], reset["joints_deg"]))
        if difference > PRESET_RESET_TOLERANCE_DEG:
            raise ValueError(
                f"{side} 本机回正点与镜像预设末点不一致（最大轴差 {difference:.4f}°），"
                f"请先保存以 arm_gesture_reset 结尾的 arm_gesture_{action} 序列"
            )

    def dispatch(self, action, args):
        common = self._common_dispatch(action)
        if common is not None:
            return common
        if action in (self.CANCEL_ACTION, "stop"):
            return self.end()
        if action not in GESTURES:
            raise ValueError(f"未知手臂语义动作 {action}")
        if args.get("confirm") is not True:
            raise ValueError("手臂动作需要显式确认 confirm=true")
        side = args.get("side")
        if not isinstance(side, str) or side not in PART:
            raise ValueError("side 必须显式选择 left 或 right")
        speed = number(args.get("speed_pct", DEFAULT_SPEED_PCT), MIN_SPEED_PCT, MAX_SPEED_PCT, "speed_pct")
        repeating = "cycles" in GESTURES[action][0]
        cycles = 1
        if repeating:
            cycles = args.get("cycles", DEFAULT_CYCLES)
            if type(cycles) is not int or not 1 <= cycles <= MAX_CYCLES:
                raise ValueError(f"cycles 须为 1 至 {MAX_CYCLES} 的整数")
        points, source = self.gesture_points(side, action)
        if source == "preset" and speed > PRESET_MAX_SPEED_PCT:
            raise ValueError(f"镜像预设的 speed_pct 不得超过 {PRESET_MAX_SPEED_PCT}")
        if repeating:
            prepare, *sweep, retreat, neutral = points
            points = [prepare] + sweep * cycles + [retreat, neutral]
        waypoint_count = len(points)
        if waypoint_count > MAX_GESTURE_WAYPOINTS:
            raise ValueError(f"手势展开后的路点不能超过 {MAX_GESTURE_WAYPOINTS} 个，请缩短序列或减少循环次数")
        timeout = PLAY_TIMEOUT * max(cycles, math.ceil(waypoint_count / MIN_REPEATING_POINTS))

        async def play(session, report):
            return await session.move_path(points, speed, 0, self.cancelled, report, timeout=timeout)

        return self.launch(action, side, play, source=source)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="从点位示教数据库导出左右臂的手势预设 JSON")
    parser.add_argument("database", type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps(export_presets(args.database), ensure_ascii=False, indent=2, allow_nan=False))
    except (sqlite3.Error, ValueError) as exc:
        parser.error(str(exc))

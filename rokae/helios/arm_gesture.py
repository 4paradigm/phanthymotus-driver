"""Helios single-arm gestures backed by robot-specific taught waypoints."""

from common.vendor_runtime import tool

from .arm_teach import TeachingCard
from .joint_move import finite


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


class ArmGesture(TeachingCard):
    PREFIX = "arm_gesture"
    ASYNC_ACTIONS = tuple(GESTURES)

    def get_tool(self):
        properties = {
            "side": {"type": "string", "enum": ["left", "right"], "default": "right",
                     "description": "选择一条已示教的手臂"},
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
        return tool(self.PREFIX, "actuator", "Helios 单臂挥手、举手和回正，执行对应手臂的已示教点位。", schema)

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
        if side not in ("left", "right"):
            raise ValueError("请选择 left 或 right")
        speed = args.get("speed_pct", 5)
        if not finite(speed) or not 1 <= speed <= 100:
            raise ValueError("speed_pct 须在 1 至 100 之间")
        cycles = args.get("cycles", 2) if action == "welcome" else 1
        if type(cycles) is not int or not 1 <= cycles <= 5:
            raise ValueError("cycles 须为 1 至 5 的整数")
        kind = "point" if action == "reset" else "sequence"
        points = self.store.get(side, kind, f"arm_gesture_{action}")
        if any(not isinstance(point["joints_deg"], list) or len(point["joints_deg"]) != 7
               or not all(map(finite, point["joints_deg"])) for point in points):
            raise ValueError("示教点必须包含七个有限关节角，请重新示教")
        if action == "welcome":
            if len(points) < 5:
                raise ValueError("挥手序列至少需要准备点、两个摆动点、退回点和回正点")
            points = points[:1] + points[1:-2] * cycles + points[-2:]
        elif action == "raise" and len(points) < 3:
            raise ValueError("举手序列至少需要准备点、举手点和回正点")

        async def play(session, report):
            return await session.move_path(points, speed, 0, self.cancelled, report)

        return self.launch(action, side, play)

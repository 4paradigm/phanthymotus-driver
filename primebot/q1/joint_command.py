"""Q1 whole-body joint targets at the low-level HAL.

This card is the only one here that bypasses the motion controller. It needs the
operator to switch the robot into 低层运控开发, which turns the high-level MC off,
so walking, waist turns and factory motions all stop working while it is in use —
and a standing robot loses the controller that holds it up. It therefore starts
disabled, needs confirm=true on every frame stream, and always ends with the
manual's soft-shutdown frame.

The card is thin: joint_move.py holds the limits and profile, the motion worker in
the vendor link process (motion.py) does the actual 500 Hz streaming.
"""
from acp import JointMoveAction
from loco import MotionCard
from common.vendor_runtime import action_schema, tool
import joint_move

SINGLE_ACTION = "move_joint"
MOVES = {
    **joint_move.MOVE,
    SINGLE_ACTION: (["name", "angle", "unit", "hold_s", "duration_s", "confirm"],
                    "按名称将一个关节转到指定绝对角度"),
}

CONTROLS = {
    "stop_move": ([], "停止本卡的关节动作并立即下发软关机帧（机器人进入阻尼保护态）"),
    "status": ([], "查看关节指令状态"),
    "info": ([], "查看卡片状态，不运动"),
    "start": ([], "启用关节直控卡"),
    "stop": ([], "停用关节直控卡；若本卡有动作在执行则取消"),
}


class JointCommandCard(MotionCard):
    PREFIX = joint_move.TOOL
    ACTION_CLASS = JointMoveAction
    DISABLED_MESSAGE = "关节直控卡已停用"

    def get_tool(self):
        schema = action_schema({**MOVES, **CONTROLS}, {
            "name": {"type": "string", "enum": list(joint_move.JOINT_NAMES),
                     "description": "要控制的关节名，可从 joint_angles 读取"},
            "angle": {"type": "number", "description": "单个关节的绝对目标角度"},
            "targets": {
                "type": "object",
                "description": "关节名到目标角度的映射，只写要动的关节；未列出的关节保持当前实测角度",
                "propertyNames": {"enum": list(joint_move.JOINT_NAMES)},
                "additionalProperties": {"type": "number"},
                "minProperties": 1,
            },
            "unit": {"type": "string", "enum": ["deg", "rad"], "default": "deg",
                     "description": "目标角度单位，默认度"},
            "hold_s": {"type": "number", "minimum": 0, "maximum": joint_move.MAX_HOLD_S,
                       "default": joint_move.DEFAULT_HOLD_S,
                       "description": "到位后保持秒数；结束后一律下发软关机帧"},
            "duration_s": {"type": "number", "minimum": 0.5, "maximum": joint_move.MAX_DURATION_S,
                           "default": joint_move.DEFAULT_DURATION_S,
                           "description": "单程过渡时长（秒），只能放慢；超过每帧 0.2 rad 时自动延长"},
            "confirm": {"type": "boolean",
                        "description": "确认机器人已切入低层运控开发、已平躺或悬挂、周围无障碍，必须显式传 true"},
        })
        schema["allOf"] = [
            {
                "if": {"properties": {"action": {"const": action}}, "required": ["action"]},
                "then": {"required": [*fields, "confirm"],
                         "properties": {"confirm": {"const": True}}},
            }
            for action, fields in ((joint_move.ACTION, ["targets"]), (SINGLE_ACTION, ["name", "angle"]))
        ]
        schema["x-is-dangerous"] = True
        # The HAL drives all 22 joints; head has none, but the base is what stops
        # being held once the MC is off, so it is claimed too.
        schema["x-resource"] = ["base", "leg", "waist", "arm_l", "arm_r"]
        schema["x-completion"] = {"actions": list(MOVES), "timeout": 180}
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop_move"},
                             "on_interrupt_all": {"action": "stop_move"}}
        return tool(joint_move.TOOL, "actuator",
                    "Q1 全身关节直控（低层 HAL）：move_joint 控制一个关节，move_joints 控制多个，"
                    "未点名关节保持当前角度。要求机器人已切入低层运控开发（高层运控关闭），"
                    "否则会冲突；到位保持后自动下发软关机帧进入阻尼保护态。每帧全量 22 关节、"
                    "单帧增量不超过 0.2 rad。默认停用，需先 start。",
                    schema)

    def dispatch(self, action, args):
        if action in (joint_move.TOOL, "status"):
            action = "info"
        if action in CONTROLS:
            return self.request(action, {"_tool_name": joint_move.TOOL})
        if action not in MOVES:
            return None
        if args.get("confirm") is not True:
            return {"state": "idle", "accepted": False,
                    "error": "关节直控需要显式传入布尔值 confirm=true；"
                             "请先确认已切入低层运控开发、机器人已平躺或悬挂、周围无障碍，未发送任何指令"}
        try:
            if action == SINGLE_ACTION:
                name = args.get("name")
                if not isinstance(name, str) or name not in joint_move.LIMITS:
                    raise ValueError("name 必须是有效的 Q1 关节名称")
                args = {**args, "targets": {name: args.get("angle")}}
            values = joint_move.move_parameters(args)
        except ValueError as exc:
            return {"state": "rejected", "accepted": False, "error": str(exc)}
        result = self.accept(joint_move.ACTION, values, joint_move.TOOL, action)
        if result.get("accepted"):
            return {**result, "position_unit": values["unit"],
                    "requirements": "低层运控开发；全量 22 关节；单帧 ≤0.2 rad；结束软关机"}
        return result

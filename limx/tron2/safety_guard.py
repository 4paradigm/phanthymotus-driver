"""TRON2 MCP entry point. This card never enables or bypasses output checks."""
import math

from common.control.collision_guard import ContactableObject, HeldObjectSpec


PARAMS = {
    "status": [],
    "check_safety": ["q_waypoints"],
    "set_contactable": ["objects"],
    "set_holding": ["holding"],
    "reload_scene": [],
    "clear_latch": ["confirm_scene_safe"],
}


def tool(metadata):
    return {
        "name": "safety_guard", "type": "actuator", "multiInstance": False,
        "description": "碰撞预检和场景管理，不下发动作；关闭卡片不会关闭电机输出前检查。",
        "inputSchema": {
            "type": "object", "additionalProperties": False, "required": ["action"],
            "properties": {
                "action": {"type": "string", "enum": list(PARAMS)},
                "q_waypoints": {"type": "array", "minItems": 1, "maxItems": 64,
                                "items": {"type": "array", "minItems": 16, "maxItems": 16,
                                          "items": {"type": "number"}},
                                "description": "双臂各7轴、pitch、yaw，单位rad；单点仅检查姿态。"},
                "objects": {"type": "array", "maxItems": 64, "items": {"type": "object"},
                            "description": "替换可接触物；name, center, half_extents_or_radius_height，单位m。"},
                "holding": {"type": ["object", "null"],
                            "properties": {"axis_in_tcp": {"type": ["array", "null"], "minItems": 3,
                                                           "maxItems": 3, "items": {"type": "number"}}},
                            "description": "arm, offset_in_tcp, half_length, radius，单位m；可选单位向量axis_in_tcp，默认+X。卸载后传null。"},
                "confirm_scene_safe": {"type": "boolean", "enum": [True],
                                       "description": "仅限现场操作员：确认机器人已完全停止且现场安全后，显式传true解除锁定。"},
                **metadata,
            },
            "x-action-params": {action: {"params": params} for action, params in PARAMS.items()},
        },
    }


def vector(value, *sizes):
    if not isinstance(value, list) or len(value) not in sizes or not all(
            type(x) in (int, float) and math.isfinite(x) for x in value):
        raise ValueError(f"Expected finite vector, length in {sizes}")
    return tuple(value)


def contactable(obj):
    if not isinstance(obj, dict) or not isinstance(obj.get("name"), str) or not obj["name"].strip():
        raise ValueError("Expected named contactable object")
    vector(obj.get("center"), 3)
    vector(obj.get("half_extents_or_radius_height"), 2, 3)
    vector([obj.get("approach_speed_scale", .35), obj.get("max_gripper_force", 40)], 2)
    return ContactableObject(**obj)


def call(safety, args):
    action = args.get("action")
    fields = args.keys() - {"action", "instance_id", "_trace_id"}
    if action not in PARAMS or fields != set(PARAMS[action]):
        raise ValueError("Invalid safety_guard action or arguments")
    try:
        if action == "check_safety":
            path = args["q_waypoints"]
            if not isinstance(path, list) or not 1 <= len(path) <= 64:
                raise ValueError("Expected 1 to 64 waypoints")
            return safety.check_trajectory([vector(q, 16) for q in path]).to_dict()
        if action == "set_contactable":
            objects = args["objects"]
            if not isinstance(objects, list) or len(objects) > 64:
                raise ValueError("Expected up to 64 objects")
            safety.set_contactable([contactable(obj) for obj in objects])
        elif action == "set_holding":
            spec = args["holding"]
            if spec is not None:
                if not isinstance(spec, dict) or spec.get("arm") not in ("left", "right"):
                    raise ValueError("Expected left/right arm or explicit null to clear")
                vector(spec.get("offset_in_tcp"), 3)
                vector([spec.get("half_length"), spec.get("radius")], 2)
                if spec.get("axis_in_tcp") is not None:
                    spec = {**spec, "axis_in_tcp": vector(spec["axis_in_tcp"], 3)}
                spec = HeldObjectSpec(**spec)
            safety.set_holding(spec)
        elif action == "reload_scene":
            safety.reload_scene()
        elif action == "clear_latch":
            safety.clear_latch(args["confirm_scene_safe"])
        return safety.status()
    except (OverflowError, OSError) as exc:
        raise ValueError("Invalid safety input or unreadable local scene") from exc

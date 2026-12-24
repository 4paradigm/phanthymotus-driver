"""TRON2 MCP entry point. This card never enables or bypasses output checks."""
import hmac
import math
import os
import re
from copy import copy

from common.control.collision_guard import ContactableObject, HeldObjectSpec


PARAMS = {
    "status": [],
    "check_safety": ["q_waypoints"],
    "set_contactable": ["objects"],
    "set_holding": ["holding"],
    "reload_scene": [],
    "clear_latch": ["confirm_scene_safe"],
    "report_intrusion": ["intruded", "source", "min_distance_m"],
}
OPTIONAL = {
    "check_safety": ["objects", "holding"],
    "report_intrusion": ["ttl_s", "verify_only"],
    "clear_latch": ["verify_only", "operator_token"],
}


def tool(metadata):
    public = {name: params for name, params in PARAMS.items() if name != "clear_latch"}
    return {
        "name": "safety_guard", "type": "actuator", "multiInstance": False,
        "description": "碰撞预检和场景管理，不下发动作；关闭卡片不会关闭电机输出前检查。",
        "inputSchema": {
            "type": "object", "additionalProperties": False, "required": ["action"],
            "properties": {
                "action": {"type": "string", "enum": list(public)},
                "q_waypoints": {"type": "array", "minItems": 1, "maxItems": 64,
                                "items": {"type": "array", "minItems": 16, "maxItems": 16,
                                          "items": {"type": "number"}},
                                "description": "双臂各7轴、pitch、yaw，单位rad；单点仅检查姿态。"},
                "objects": {"type": "array", "maxItems": 64, "items": {"type": "object"},
                            "description": "可接触物：name, center, half_extents_or_radius_height，单位m。预检仅临时追加。"},
                "holding": {"type": ["object", "null"],
                            "properties": {"shape": {"type": "string", "enum": ["capsule", "cylinder"],
                                                     "default": "capsule",
                                                     "description": "half_length 为胶囊直段半长或平底圆柱半高。"},
                                           "axis_in_tcp": {"type": ["array", "null"], "minItems": 3,
                                                           "maxItems": 3, "items": {"type": "number"}}},
                            "description": "arm, offset_in_tcp, half_length, radius，单位m；可选单位向量axis_in_tcp，默认+X。卸载后传null。"},
                "intruded": {"type": "boolean", "description": "当前来源是否检测到入侵。"},
                "source": {"type": "string", "minLength": 1, "maxLength": 128},
                "min_distance_m": {"type": "number", "minimum": 0},
                "ttl_s": {"type": "number", "exclusiveMinimum": 0, "default": 1.5},
                "verify_only": {"type": "boolean", "enum": [True], "description": "验证模式，不允许解除已有锁定。"},
                **metadata,
            },
            "x-action-params": {action: {"params": params + OPTIONAL.get(action, [])}
                                for action, params in public.items()},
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


def contactables(objects):
    if not isinstance(objects, list) or len(objects) > 64:
        raise ValueError("Expected up to 64 objects")
    return [contactable(obj) for obj in objects]


def held_object(spec):
    if spec is None:
        return None
    if not isinstance(spec, dict) or spec.get("arm") not in ("left", "right"):
        raise ValueError("Expected left/right arm or explicit null to clear")
    vector(spec.get("offset_in_tcp"), 3)
    vector([spec.get("half_length"), spec.get("radius")], 2)
    if spec.get("axis_in_tcp") is not None:
        spec = {**spec, "axis_in_tcp": vector(spec["axis_in_tcp"], 3)}
    return HeldObjectSpec(**spec)


def call(safety, args):
    action = args.get("action")
    fields = args.keys() - {"action", "instance_id", "_trace_id"}
    if action not in PARAMS or not set(PARAMS[action]) <= fields <= set(PARAMS[action] + OPTIONAL.get(action, [])):
        raise ValueError("Invalid safety_guard action or arguments")
    if "verify_only" in fields and args["verify_only"] is not True:
        raise ValueError("verify_only must be literal true when supplied")
    try:
        if action == "check_safety":
            path = args["q_waypoints"]
            if not isinstance(path, list) or not 1 <= len(path) <= 64:
                raise ValueError("Expected 1 to 64 waypoints")
            waypoints = [vector(q, 16) for q in path]
            if not fields.intersection(("objects", "holding")):
                return safety.check_trajectory(waypoints).to_dict()
            # Augment a single scene snapshot; preserve static geometry and the live monitor.
            guard = copy(safety.guard)
            if "objects" in args:
                guard.set_contactable([*guard.contactable, *contactables(args["objects"])])
            if "holding" in args:
                if guard.held_object is not None:
                    raise ValueError("Cannot override the current held object")
                guard.set_holding(held_object(args["holding"]))
            return guard.check_trajectory(waypoints).to_dict()
        if action == "report_intrusion":
            source = args["source"]
            if not isinstance(source, str) or source.startswith("verify_safety_guard:") != ("verify_only" in fields):
                raise ValueError("Expected a matching intrusion source and verification mode")
            if "verify_only" in fields:
                token = re.fullmatch(r"verify_safety_guard:([0-9a-f]{32})", source)
                if not token:
                    raise ValueError("Invalid synthetic intrusion source")
                if args["intruded"] is True:
                    servo = safety.adapter.arm_servo if safety.adapter else None
                    if not (servo and servo.running and servo.dry_run and servo.verify_only
                            and servo.input_topic == "/verify_safety_guard/v" + token[1]):
                        raise ValueError("Verification stream not owned")
            safety.report_intrusion(args["intruded"], source, args["min_distance_m"], args.get("ttl_s", 1.5))
        elif action == "set_contactable":
            safety.set_contactable(contactables(args["objects"]))
        elif action == "set_holding":
            safety.set_holding(held_object(args["holding"]))
        elif action == "reload_scene":
            safety.reload_scene()
        elif action == "clear_latch":
            if "verify_only" in fields:
                # No await between this gate and the runtime owner/idle check.
                state = safety.status()
                if (state["busy"] or state["motion_uncertain"] or state["manual_unload_required"]
                        or state["holding"] is not None or state["recovery"] != "idle"
                        or state["intrusion"]["intruded"]):
                    raise ValueError("Verification cannot clear a live or latched state")
                safety.clear_latch(args["confirm_scene_safe"], verify_only=True)
            else:
                expected = os.environ.get("SAFETY_OPERATOR_TOKEN")
                if expected:
                    supplied = args.get("operator_token")
                    try:
                        authorized = isinstance(supplied, str) and hmac.compare_digest(
                            expected.encode(), supplied.encode())
                    except UnicodeError:
                        authorized = False
                    if not authorized:
                        raise ValueError("Operator authorization required")
                safety.clear_latch(args["confirm_scene_safe"])
        return safety.status()
    except (OverflowError, OSError) as exc:
        raise ValueError("Invalid safety input or unreadable local scene") from exc

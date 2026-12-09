"""ROS-free gripper command contract for Leju Kuavo 5-W.

Turns a normalized ``[0, 1]`` jaw position into the message body for the
deployment's confirmed ROS 1 command topic/service. Deliberately free of
``rclpy`` / ``std_msgs`` imports so it can be unit-tested off-robot, mirroring
how ``controlled_spatial`` stays importable without ROS.

The exact gripper interface is deployment-specific (``/end_effector_type`` is
unset on the inspected 5-W). ``GripperPlugin`` therefore reads the transport
from ``config.yaml`` (``plugins.grasp.claw.cmd``) and this module shapes the
payload for a small set of common std/ROS message types plus an explicit
``payload`` template for anything custom.
"""

from __future__ import annotations

import copy
import math

OPEN_POSITION = 0.0
CLOSED_POSITION = 1.0

# Kuavo 5-W parallel claw: position 0 = closed, 100 = open (opposite our
# normalized 0=open/1=closed), split into named left/right claws.
LEJU_CLAW_NAMES = {"left": "left_claw", "right": "right_claw"}


def validate_position(value, field="position"):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(field + "_must_be_number")
    number = float(value)
    if not math.isfinite(number) or number < 0.0 or number > 1.0:
        raise ValueError(field + "_out_of_range")
    return number


def validate_side(side):
    if side not in ("left", "right", "both"):
        raise ValueError("side_must_be_left_right_or_both")
    return side


def resolve_position(action, args, open_position=OPEN_POSITION,
                     closed_position=CLOSED_POSITION):
    """Map an action to a normalized position; ``set`` reads ``position``."""
    if action == "open":
        return validate_position(open_position, "open_position")
    if action == "close":
        return validate_position(closed_position, "closed_position")
    return validate_position(args.get("position"), "position")


def _render(template, position, side):
    if isinstance(template, str):
        if template == "{position}":
            return float(position)
        if template == "{side}":
            return side
        return template
    if isinstance(template, list):
        return [_render(item, position, side) for item in template]
    if isinstance(template, dict):
        return {key: _render(value, position, side) for key, value in template.items()}
    return template


def build_leju_claw_payload(position, sides, velocity=50.0, effort=1.0, name_map=None):
    """One ``kuavo_msgs/lejuClawCommand`` body for the given sides.

    ``position`` is our normalized 0=open/1=closed; the claw expects
    0=closed/100=open, so it is inverted. Multiple sides travel in a single
    message so both claws move from one command, matching the vendor example.
    """
    names = dict(LEJU_CLAW_NAMES)
    if isinstance(name_map, dict):
        names.update({k: v for k, v in name_map.items() if k in names and isinstance(v, str)})
    ordered = [s for s in ("left", "right") if s in sides] or ["left"]
    claw_position = round((1.0 - float(position)) * 100.0, 2)
    return {
        "header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""},
        "data": {
            "name": [names[s] for s in ordered],
            "position": [claw_position for _ in ordered],
            "velocity": [float(velocity) for _ in ordered],
            "effort": [float(effort) for _ in ordered],
        },
    }


def build_payload(msg_type, position, joint_name="gripper", extra=None,
                  template=None, side="both", velocity=50.0, effort=1.0,
                  name_map=None):
    """Return the ROS 1 message body for one gripper target.

    ``template`` (a dict/list/scalar) wins when supplied and may contain the
    ``{position}`` / ``{side}`` placeholders. Otherwise ``msg_type`` selects a
    built-in shape. Raises ``ValueError`` on an unsupported type so a wrong
    deployment config fails loudly instead of silently sending a bad command.
    """
    if template is not None:
        return _render(template, position, side)
    if msg_type in ("std_msgs/Float64", "std_msgs/Float32"):
        payload = {"data": float(position)}
    elif msg_type in ("std_msgs/Float64MultiArray", "std_msgs/Float32MultiArray"):
        payload = {"data": [float(position)]}
    elif msg_type == "std_msgs/Bool":
        payload = {"data": bool(position >= 0.5)}
    elif msg_type == "std_msgs/Int32":
        payload = {"data": int(round(position * 100.0))}
    elif msg_type == "sensor_msgs/JointState":
        payload = {
            "header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""},
            "name": [str(joint_name)],
            "position": [float(position)],
            "velocity": [],
            "effort": [],
        }
    elif msg_type == "kuavo_msgs/lejuClawCommand":
        payload = build_leju_claw_payload(position, [side], velocity, effort, name_map)
    else:
        raise ValueError("gripper_unsupported_msg_type:" + str(msg_type))
    if extra:
        for key, value in copy.deepcopy(extra).items():
            payload.setdefault(key, value)
    return payload


def cmd_targets(cmd, side):
    """Resolve command targets for a side.

    ``cmd`` shape (config.yaml)::

        type: topic | service
        msg_type: std_msgs/Float64        # or srv_type for service
        topic: /gripper_cmd               # or service:
        left_topic / right_topic          # optional per-side override
        joint_name: gripper               # sensor_msgs/JointState only
        payload: {...}                    # optional custom template

    Returns a list of ``{'kind', 'target', 'msg_type'|'srv_type', 'side'}``.
    """
    cmd = cmd or {}
    kind = str(cmd.get("type") or "topic").lower()
    if kind not in ("topic", "service"):
        raise ValueError("gripper_cmd_type_must_be_topic_or_service")
    type_key = "msg_type" if kind == "topic" else "srv_type"
    default_type = cmd.get(type_key)
    sides = ("left", "right") if side == "both" else (side,)
    targets = []
    for one in sides:
        target = cmd.get(f"{one}_{kind}") or cmd.get(kind)
        if not target:
            raise ValueError(f"gripper_{one}_{kind}_not_configured")
        target_type = cmd.get(f"{one}_{type_key}") or default_type
        if not target_type:
            raise ValueError(f"gripper_{type_key}_not_configured")
        targets.append({"kind": kind, "target": str(target),
                        type_key: str(target_type), "side": one})
    return targets


def is_configured(cmd, side="both"):
    try:
        cmd_targets(cmd, side)
        return True
    except ValueError:
        return False

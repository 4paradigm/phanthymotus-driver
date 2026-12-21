"""Message conversion for a read-only A3 ROS capture adapter."""
import base64
from copy import deepcopy
import json


def header_seconds(message):
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError("invalid ROS source stamp")
    value = stamp.sec + stamp.nanosec / 1e9
    if value <= 0:
        raise ValueError("missing ROS source timestamp")
    return value


def frame_packet(stream, message):
    return {"stream": stream, "captured_at_s": header_seconds(message),
            "data_base64": base64.b64encode(bytes(message.data)).decode("ascii")}


def joint_packet(name, message, mapping):
    # Mapping is supplied explicitly from verified site configuration, not inferred.
    group = {k: deepcopy(mapping[k]) for k in ("unit", "layout", "aliases", "trailing_positions") if k in mapping}
    if "unit" not in group:
        raise ValueError("explicit joint unit required")
    group["captured_at_s"] = header_seconds(message)
    group["message"] = {"header": {"frame_id": message.header.frame_id},
                        "name": list(message.name), "position": list(message.position)}
    return {"name": name, "group": group}


def detection_packet(message):
    value = json.loads(message.data)
    if not isinstance(value, dict) or "image_stamp" not in value:
        raise ValueError("VOP result lacks source image_stamp")
    return value

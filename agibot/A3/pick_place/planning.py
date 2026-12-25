"""Replay RGB-D geometry and Cartesian candidates; NOT an executable joint plan."""
import base64
import math
import statistics
import struct
import zlib

from common.control.rotation import is_unit
from .geometry import backproject_rectified, transform_point


def number(value):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
        raise ValueError("expected finite number")
    return float(value)


def vector(value, size):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError(f"expected vector of size {size}")
    return [number(v) for v in value]


def select_target(objects, target_label, target_id=None):
    """Match a canonical VOP class; leave ambiguous choices to the caller."""
    if not isinstance(target_label, str) or not target_label.strip():
        raise ValueError("target_label must be a nonempty VOP class")
    if not isinstance(objects, list) or any(not isinstance(obj, dict) for obj in objects):
        raise ValueError("invalid object list")
    candidates = [obj for obj in objects if isinstance(obj.get("label"), str)
                  and obj["label"].strip().casefold() == target_label.strip().casefold()]
    if target_id is not None:
        candidates = [obj for obj in candidates if obj.get("id") == target_id]
    if len(candidates) != 1:
        return {"ok": False, "code": "TARGET_NOT_FOUND" if not candidates else "TARGET_AMBIGUOUS",
                "target_label": target_label, "candidates": candidates}
    return {"ok": True, "target_id": candidates[0]["id"], "target": candidates[0]}


def build_preview(observation, profile, target_id, place_id, now):
    if not isinstance(observation, dict) or not isinstance(profile, dict):
        raise ValueError("observation and profile must be objects")
    for identifier in (observation["id"], observation["calibration_id"], target_id, place_id):
        if not isinstance(identifier, str) or not 1 <= len(identifier) <= 128:
            raise ValueError("observation, calibration, target and place identifiers must be short nonempty strings")
    age = now - number(observation["captured_at_s"])
    if age < 0 or age > 5:
        raise ValueError("replay observation is stale or from the future (maximum 5 seconds)")
    if observation.get("rectified") is not True or observation.get("rgb_depth_registered") is not True:
        raise ValueError("registered rectified RGB-D declaration required")
    if observation["calibration_id"] != profile["calibration_id"]:
        raise ValueError("calibration version mismatch")
    width, height = observation["width"], observation["height"]
    if any(type(n) is not int or n <= 0 for n in (width, height)) or width * height > 640 * 480:
        raise ValueError("replay depth size must be positive and at most 640x480 pixels")
    if profile["image_size"] != [width, height]:
        raise ValueError("K must describe the supplied depth resolution")
    encoded = observation["depth_zlib_base64"]
    if not isinstance(encoded, str) or len(encoded) > 2_000_000:
        raise ValueError("depth payload too large")
    compressed = base64.b64decode(encoded, validate=True)
    decoder = zlib.decompressobj()
    expected = width * height * 2
    raw = decoder.decompress(compressed, expected + 1)
    if len(raw) != expected or not decoder.eof or decoder.unused_data or decoder.unconsumed_tail:
        raise ValueError("depth must be exactly width*height little-endian uint16")
    objects = observation["objects"]
    if not isinstance(objects, list) or len(objects) > 100 or any(not isinstance(v, dict) for v in objects):
        raise ValueError("invalid object list")
    targets = [v for v in objects if v.get("id") == target_id]
    if len(targets) != 1:
        raise ValueError("target must identify exactly one object in this observation")
    target = targets[0]
    labels = profile["supported_labels"]
    if not isinstance(labels, list) or any(not isinstance(v, str) for v in labels) or target["label"] not in labels:
        raise ValueError("object label has no grasp profile")
    bbox = target["bbox_xyxy"]
    if not isinstance(bbox, list) or len(bbox) != 4 or any(type(v) is not int for v in bbox):
        raise ValueError("bbox must contain four integer pixel coordinates")
    x0, y0, x1, y1 = bbox
    if not (0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height):
        raise ValueError("bbox outside image")
    u, v = (x0 + x1 - 1) // 2, (y0 + y1 - 1) // 2
    samples = [struct.unpack_from("<H", raw, (y * width + x) * 2)[0]
               for y in range(max(y0, v - 1), min(y1, v + 2))
               for x in range(max(x0, u - 1), min(x1, u + 2))]
    valid = [d for d in samples if d > 0]
    if len(valid) < max(1, math.ceil(len(samples) * .5)):
        raise ValueError("insufficient valid depth near target center")
    camera_point = backproject_rectified([u, v], statistics.median(valid), profile["K"],
                                        depth_scale_m=profile["depth_scale_m"])
    surface = transform_point(profile["T_base_camera"], camera_point)
    offset = vector(profile["surface_to_grasp_m"], 3)
    grasp = [a + b for a, b in zip(surface, offset)]
    place = vector(profile["places"][place_id], 3)
    orientation = vector(profile["orientation_xyzw"], 4)
    if not is_unit(orientation):
        raise ValueError("orientation must be a unit xyzw quaternion")
    lift = number(profile["lift_m"])
    if not 0 < lift <= .2:
        raise ValueError("preview lift must be in (0,0.2] metres")
    lifted = [grasp[0], grasp[1], grasp[2] + lift]
    transfer = [place[0], place[1], max(lifted[2], place[2] + lift)]
    points = {"approach": lifted, "grasp": grasp, "lift": lifted,
              "transfer": transfer, "place": place, "retreat": transfer}
    bounds = profile["workspace_bounds_m"]
    if len(bounds) != 3:
        raise ValueError("three workspace axis bounds required")
    bounds = [vector(pair, 2) for pair in bounds]
    if any(lo >= hi for lo, hi in bounds):
        raise ValueError("invalid workspace bounds")
    for point in points.values():
        if any(not lo <= p <= hi for p, (lo, hi) in zip(point, bounds)):
            raise ValueError("Cartesian candidate outside workspace")
    return {"observation_id": observation["id"], "target_id": target_id,
            "place_id": place_id, "calibration_id": profile["calibration_id"],
            "surface_point_base_m": list(surface), "waypoints_m": points,
            "orientation_xyzw": orientation, "motion_ready": False,
            "verification_level": "offline_geometry_only",
            "unchecked": ["actual_calibration", "target_tracking", "A3_IK", "joint_limits",
                          "trajectory_collision", "finger_profile", "physical_grasp"]}

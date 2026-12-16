"""Panther vendor SLAM + Nav2 controlled mapping, semantic tags and navigation.

Body ROS stays on domain 0. All calls are made outside executor callbacks; the
existing bundle executor spins this independent node. No SLAM stack is launched
or controller configuration changed by the card.
"""
from __future__ import annotations

from copy import copy
from dataclasses import dataclass
import json
import math
import os
import re
import shutil
import socket
import sqlite3
import threading
import time
import uuid
from contextlib import nullcontext
from functools import wraps
from pathlib import Path


def safe_name(value):
    value = str(value).strip()
    if not re.fullmatch(r"[\w\-\u4e00-\u9fff]{1,64}", value):
        raise ValueError("name must contain 1–64 letters, numbers, underscores or hyphens")
    return value


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def normalize_angle(angle):
    """Return an angle in [-pi, pi)."""
    value = float(angle)
    if not math.isfinite(value):
        raise ValueError("angle must be finite")
    return math.remainder(value, 2 * math.pi)


LOCALIZATION_MAX_ERROR_M = 0.25
LOCALIZATION_MAX_YAW_ERROR_RAD = math.radians(20.0)


def pose_matches_localization_seed(pose, seed):
    """Return whether a live pose is close enough to a requested seed."""
    try:
        distance = math.hypot(
            float(pose["x"]) - float(seed["x"]),
            float(pose["y"]) - float(seed["y"]),
        )
        yaw_error = abs(normalize_angle(
            float(pose["yaw"]) - float(seed["yaw"])
        ))
    except (KeyError, TypeError, ValueError, OverflowError):
        return False
    return (
        math.isfinite(distance)
        and math.isfinite(yaw_error)
        and distance <= LOCALIZATION_MAX_ERROR_M
        and yaw_error <= LOCALIZATION_MAX_YAW_ERROR_RAD
    )


class MapActionId(str):
    """Action id released to ACP only after the MCP response is written."""

    __slots__ = ()
    response_mark = "panther_map_action"


@dataclass(frozen=True)
class StraightPlan:
    """Immutable geometry for one straight-line navigation attempt."""

    start_x: float
    start_y: float
    target_x: float
    target_y: float
    target_yaw: float
    travel_yaw: float
    distance_m: float


def build_straight_plan(start, target):
    """Build a straight plan without commanding or mutating the robot."""
    values = {}
    for name, source in (("start", start), ("target", target)):
        for key in ("x", "y", "yaw"):
            try:
                value = float(source[key])
            except (KeyError, TypeError, ValueError, OverflowError) as exc:
                raise ValueError(f"{name}.{key} must be a finite number") from exc
            if not math.isfinite(value):
                raise ValueError(f"{name}.{key} must be a finite number")
            values[f"{name}_{key}"] = value

    dx = values["target_x"] - values["start_x"]
    dy = values["target_y"] - values["start_y"]
    distance = math.hypot(dx, dy)
    travel_yaw = (values["start_yaw"] if distance <= 1e-6
                  else math.atan2(dy, dx))
    return StraightPlan(
        start_x=float(values["start_x"]),
        start_y=float(values["start_y"]),
        target_x=float(values["target_x"]),
        target_y=float(values["target_y"]),
        target_yaw=normalize_angle(values["target_yaw"]),
        travel_yaw=normalize_angle(travel_yaw),
        distance_m=distance,
    )


def straight_plan_progress(plan, pose):
    """Return current along-line progress and angular errors."""
    pose_x = float(pose["x"])
    pose_y = float(pose["y"])
    pose_yaw = normalize_angle(pose["yaw"])
    if not all(math.isfinite(value) for value in (pose_x, pose_y)):
        raise ValueError("pose.x and pose.y must be finite")

    dx = plan.target_x - pose_x
    dy = plan.target_y - pose_y
    along_track = (
        math.cos(plan.travel_yaw) * (pose_x - plan.start_x)
        + math.sin(plan.travel_yaw) * (pose_y - plan.start_y)
    )
    cross_track = (
        -math.sin(plan.travel_yaw) * (pose_x - plan.start_x)
        + math.cos(plan.travel_yaw) * (pose_y - plan.start_y)
    )
    return {
        "along_track_m": along_track,
        "remaining_m": math.hypot(dx, dy),
        "cross_track_m": cross_track,
        "travel_yaw_error_rad": normalize_angle(plan.travel_yaw - pose_yaw),
        "final_yaw_error_rad": normalize_angle(plan.target_yaw - pose_yaw),
    }


@dataclass(frozen=True)
class RoutePoint:
    """One ordered route reference to a saved map tag."""

    tag_name: str
    is_corner: bool = False
    pass_through: bool = False


def normalize_route_points(points):
    """Validate route points from a list or a JSON-encoded list."""
    if isinstance(points, str):
        try:
            points = json.loads(points)
        except json.JSONDecodeError as exc:
            raise ValueError("points must be a JSON array") from exc
    if not isinstance(points, (list, tuple)) or len(points) < 2:
        raise ValueError("points must contain at least two route points")

    normalized = []
    seen = set()
    for index, item in enumerate(points):
        if isinstance(item, RoutePoint):
            tag_name = safe_name(item.tag_name)
            is_corner = item.is_corner
            pass_through = item.pass_through
        elif isinstance(item, dict):
            tag_name = safe_name(item.get("tag_name", ""))
            is_corner = item.get("is_corner", False)
            pass_through = item.get("pass_through", False)
        else:
            raise ValueError(f"points[{index}] must be an object")
        if type(is_corner) is not bool:
            raise ValueError(f"points[{index}].is_corner must be a boolean")
        if type(pass_through) is not bool:
            raise ValueError(f"points[{index}].pass_through must be a boolean")
        if is_corner and pass_through:
            raise ValueError(
                f"points[{index}] cannot be both corner and pass_through")
        if tag_name in seen:
            raise ValueError(f"duplicate route tag: {tag_name}")
        seen.add(tag_name)
        normalized.append(RoutePoint(
            tag_name=tag_name,
            is_corner=is_corner,
            pass_through=pass_through,
        ))
    return tuple(normalized)


def route_points_payload(points):
    """Return the stable JSON payload used by the spatial store."""
    payload = []
    for point in normalize_route_points(points):
        item = {
            "tag_name": point.tag_name,
            "is_corner": point.is_corner,
        }
        if point.pass_through:
            item["pass_through"] = True
        payload.append(item)
    return payload


def parse_route_name_list(value, field_name):
    """Parse a comma/whitespace-separated tag list or a JSON string array."""
    if value is None:
        return []
    if isinstance(value, str):
        names = [item for item in re.split(r"[,，\s]+", value.strip()) if item]
    elif isinstance(value, (list, tuple)):
        names = [str(item).strip() for item in value]
    else:
        raise ValueError(f"{field_name} must be a string or string array")
    return [safe_name(name) for name in names]


def simple_route_points(ordered_tags, corner_tags=None, pass_through_tags=None):
    """Build route point objects from three human-editable tag lists."""
    ordered = parse_route_name_list(ordered_tags, "ordered_tags")
    corners = set(parse_route_name_list(corner_tags, "is_corner"))
    pass_through = set(parse_route_name_list(
        pass_through_tags, "pass_through"))
    if len(ordered) < 2:
        raise ValueError("ordered_tags must contain at least two tag names")
    unknown = (corners | pass_through) - set(ordered)
    if unknown:
        raise ValueError(
            "corner/pass-through tags are not in ordered_tags: "
            + ", ".join(sorted(unknown)))
    overlap = corners & pass_through
    if overlap:
        raise ValueError(
            "tags cannot be both corner and pass-through: "
            + ", ".join(sorted(overlap)))
    return normalize_route_points([
        {
            "tag_name": name,
            "is_corner": name in corners,
            "pass_through": name in pass_through,
        }
        for name in ordered
    ])


def find_route_index(route, tag_name):
    """Return the exact route index for a tag name."""
    for index, point in enumerate(route):
        if point.tag_name == tag_name:
            return index
    raise ValueError(f"tag {tag_name!r} is not part of the route")


def plan_route_target_indices(route, start_tag, target_tag):
    """Return every corner in travel order, followed by the destination.

    The destination is excluded from the intermediate-corner scan. This keeps
    a corner at the destination terminal instead of treating it as a detour.
    """
    route = normalize_route_points(route)
    start_index = find_route_index(route, start_tag)
    target_index = find_route_index(route, target_tag)
    if start_index == target_index:
        raise ValueError("start_tag and target_tag must be different")

    step = 1 if target_index > start_index else -1
    targets = [
        index for index in range(start_index + step, target_index, step)
        if route[index].is_corner or route[index].pass_through
    ]
    targets.append(target_index)
    return tuple(targets)


def route_direction(route, start_tag, target_tag):
    """Return +1 for route order and -1 for reverse travel."""
    route = normalize_route_points(route)
    start_index = find_route_index(route, start_tag)
    target_index = find_route_index(route, target_tag)
    if start_index == target_index:
        raise ValueError("start_tag and target_tag must be different")
    return 1 if target_index > start_index else -1


def build_route_segment_target(route, tags_by_name, target_index,
                               final_index, direction, next_target_index=None):
    """Build a segment target using corner departure or final tag heading."""
    route = normalize_route_points(route)
    if direction not in (-1, 1):
        raise ValueError("route direction must be +1 or -1")
    if not 0 <= target_index < len(route):
        raise ValueError("route target index is out of range")
    target_point = route[target_index]
    try:
        target = dict(tags_by_name[target_point.tag_name])
    except KeyError as exc:
        raise ValueError(
            f"route tag {target_point.tag_name!r} is not available") from exc
    if target_index == final_index:
        return target

    if next_target_index is None:
        next_index = target_index + direction
    else:
        next_index = int(next_target_index)
        if (next_index - target_index) * direction <= 0:
            raise ValueError(
                "next route target must be ahead in the travel direction")
    if not 0 <= next_index < len(route):
        raise ValueError("route has no point after an intermediate corner")
    next_tag_name = route[next_index].tag_name
    try:
        next_tag = tags_by_name[next_tag_name]
    except KeyError as exc:
        raise ValueError(f"route tag {next_tag_name!r} is not available") from exc
    dx = float(next_tag["x"]) - float(target["x"])
    dy = float(next_tag["y"]) - float(target["y"])
    if not math.isfinite(dx) or not math.isfinite(dy):
        raise ValueError("route coordinates must be finite")
    if math.hypot(dx, dy) > 1e-6:
        target["yaw"] = normalize_angle(math.atan2(dy, dx))
    return target


def straight_nav_settings(config):
    """Read and validate the low-speed straight-navigation settings."""
    config = config or {}
    enabled = config.get("straight_nav_enabled", False)
    if type(enabled) is not bool:
        raise ValueError("straight_nav_enabled must be a boolean")
    local_override_enabled = config.get("straight_nav_local_override_enabled", True)
    if type(local_override_enabled) is not bool:
        raise ValueError("straight_nav_local_override_enabled must be a boolean")
    obstacle_probe_enabled = config.get("straight_nav_obstacle_probe_enabled", False)
    if type(obstacle_probe_enabled) is not bool:
        raise ValueError("straight_nav_obstacle_probe_enabled must be a boolean")
    numeric = {
        "linear_speed_mps": ("straight_nav_linear_speed_mps", 0.15, 0.01, 0.50),
        "angular_speed_radps": ("straight_nav_angular_speed_radps", 0.30, 0.05, 1.00),
        "position_tolerance_m": ("straight_nav_position_tolerance_m", 0.10, 0.02, 0.25),
        "approach_decel_mps2": (
            "straight_nav_approach_decel_mps2", 0.12, 0.05, 0.50),
        "approach_min_speed_mps": (
            "straight_nav_approach_min_speed_mps", 0.08, 0.03, 0.20),
        "yaw_tolerance_rad": ("straight_nav_yaw_tolerance_rad", math.radians(2.0),
                              math.radians(0.5), math.radians(10.0)),
        "final_settle_s": ("straight_nav_final_settle_s", 0.80, 0.20, 2.00),
        "pose_timeout_s": ("straight_nav_pose_timeout_s", 0.50, 0.20, 2.00),
        "costmap_timeout_s": ("straight_nav_costmap_timeout_s", 1.50, 0.30, 5.00),
        "local_costmap_timeout_s": ("straight_nav_local_costmap_timeout_s", 0.50, 0.20, 2.00),
        "max_global_cost": ("straight_nav_max_global_cost", 0.0, 0.0, 99.0),
        "max_local_cost": ("straight_nav_max_local_cost", 0.0, 0.0, 99.0),
        "obstacle_lookahead_m": ("straight_nav_obstacle_lookahead_m", 1.00, 0.30, 3.00),
        "obstacle_clear_hold_s": ("straight_nav_obstacle_clear_hold_s", 1.00, 0.20, 5.00),
        "obstacle_probe_after_s": ("straight_nav_obstacle_probe_after_s", 3.00, 1.00, 10.00),
        "obstacle_probe_angle_deg": (
            "straight_nav_obstacle_probe_angle_deg", 30.0, 10.0, 30.0),
        "obstacle_probe_nudge_m": (
            "straight_nav_obstacle_probe_nudge_m", 0.35, 0.10, 0.60),
        "obstacle_probe_hold_m": (
            "straight_nav_obstacle_probe_hold_m", 0.65, 0.20, 1.20),
        "obstacle_probe_search_max_m": (
            "straight_nav_obstacle_probe_search_max_m", 1.20, 0.65, 2.00),
        "obstacle_probe_speed_mps": (
            "straight_nav_obstacle_probe_speed_mps", 0.12, 0.05, 0.20),
        "obstacle_probe_max_heading_error_deg": (
            "straight_nav_obstacle_probe_max_heading_error_deg", 10.0, 3.0, 15.0),
        "obstacle_probe_max_cross_track_m": (
            "straight_nav_obstacle_probe_max_cross_track_m", 0.08, 0.03, 0.12),
        "max_cross_track_m": ("straight_nav_max_cross_track_m", 0.12, 0.05, 0.25),
        "tracking_lookahead_m": (
            "straight_nav_tracking_lookahead_m", 0.65, 0.25, 1.50),
        "tracking_heading_gain": (
            "straight_nav_tracking_heading_gain", 0.90, 0.20, 2.00),
        "tracking_yaw_damping_gain": (
            "straight_nav_tracking_yaw_damping_gain", 0.25, 0.00, 1.00),
        "tracking_min_angular_speed_radps": (
            "straight_nav_tracking_min_angular_speed_radps", 0.03, 0.00, 0.10),
        "stuck_window_s": ("straight_nav_stuck_window_s", 2.50, 1.00, 5.00),
        "min_linear_progress_m": ("straight_nav_min_linear_progress_m", 0.03, 0.01, 0.10),
        "min_yaw_progress_rad": ("straight_nav_min_yaw_progress_rad", math.radians(2.0),
                                 math.radians(1.0), math.radians(10.0)),
        "command_rate_hz": ("straight_nav_command_rate_hz", 10.0, 5.0, 20.0),
        "route_timeout_s": ("straight_nav_route_timeout_s", 600.0, 30.0, 3600.0),
        "route_start_tolerance_m": ("straight_nav_route_start_tolerance_m", 1.5, 0.1, 3.0),
    }
    result = {}
    for name, (key, default, minimum, maximum) in numeric.items():
        raw = config.get(key, default)
        if isinstance(raw, bool):
            raise ValueError(f"{key} must be a finite number")
        try:
            value = float(raw)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"{key} must be a finite number") from exc
        if not math.isfinite(value) or not minimum <= value <= maximum:
            raise ValueError(f"{key} must be between {minimum:g} and {maximum:g}")
        result[name] = value

    raw_retry_limit = config.get("straight_nav_cross_track_retry_limit", 0)
    if isinstance(raw_retry_limit, bool):
        raise ValueError("straight_nav_cross_track_retry_limit must be an integer")
    try:
        retry_limit = int(raw_retry_limit)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("straight_nav_cross_track_retry_limit must be an integer") from exc
    if float(raw_retry_limit) != retry_limit or not 0 <= retry_limit <= 5:
        raise ValueError("straight_nav_cross_track_retry_limit must be between 0 and 5")

    raw_probe_limit = config.get("straight_nav_obstacle_probe_attempt_limit", 2)
    if isinstance(raw_probe_limit, bool):
        raise ValueError("straight_nav_obstacle_probe_attempt_limit must be an integer")
    try:
        probe_limit = int(raw_probe_limit)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("straight_nav_obstacle_probe_attempt_limit must be an integer") from exc
    if float(raw_probe_limit) != probe_limit or not 1 <= probe_limit <= 2:
        raise ValueError("straight_nav_obstacle_probe_attempt_limit must be between 1 and 2")

    topic = str(config.get("straight_nav_cmd_topic", "/cmd_vel")).strip()
    if not topic.startswith("/") or any(char.isspace() for char in topic):
        raise ValueError("straight_nav_cmd_topic must be an absolute ROS topic without whitespace")
    result["cmd_topic"] = topic
    result["enabled"] = enabled
    result["local_override_enabled"] = local_override_enabled
    result["obstacle_probe_enabled"] = obstacle_probe_enabled
    result["obstacle_probe_angle_rad"] = math.radians(
        result.pop("obstacle_probe_angle_deg"))
    result["obstacle_probe_max_heading_error_rad"] = math.radians(
        result.pop("obstacle_probe_max_heading_error_deg"))
    result["cross_track_retry_limit"] = retry_limit
    result["obstacle_probe_attempt_limit"] = probe_limit
    if result["approach_min_speed_mps"] > result["linear_speed_mps"]:
        raise ValueError(
            "straight_nav_approach_min_speed_mps must not exceed "
            "straight_nav_linear_speed_mps")
    return result


@dataclass(frozen=True)
class StraightMotion:
    """One command and state returned by the pure straight-navigation state machine."""

    linear_x: float
    angular_z: float
    phase: str
    reason: str
    terminal: bool = False


class StraightNavigator:
    """Pure turn-drive-turn state machine; ROS I/O and safety reads stay outside."""

    TERMINAL_PHASES = frozenset(("completed", "failed", "cancelled"))

    def __init__(self, settings, timeout_s=180.0):
        self.settings = dict(settings)
        self.timeout_s = float(timeout_s)
        self.phase = "idle"
        self.plan = None
        self.pass_through = False
        self.deadline = 0.0
        self.clear_since = None
        self.failed_reason = ""
        self._motion_kind = ""
        self._motion_ref_value = None
        self._motion_since = 0.0
        self._last_yaw = None
        self._yaw_accum = 0.0
        self.final_settle_since = None
        self._tracking_last_yaw = None
        self._tracking_last_time = None
        self._tracking_yaw_rate = 0.0
        self.blocked_since = None
        self.obstacle_probe_attempts = 0
        self.probe_sides_tried = set()
        self.probe_side = ""
        self.probe_heading = None
        self.probe_origin = None
        self.probe_hold_origin = None
        self.probe_hold_distance_used = 0.0
        self.cross_track_retries = 0

    @staticmethod
    def _zero(phase, reason, terminal=False):
        return StraightMotion(0.0, 0.0, phase, reason, terminal)

    def start(self, plan, now=None, pass_through=False, start_blocked=False):
        now = time.monotonic() if now is None else float(now)
        self.plan = plan
        self.pass_through = bool(pass_through)
        initial_probe = bool(
            start_blocked and self.settings["obstacle_probe_enabled"])
        self.phase = (
            "wait_for_clear"
            if initial_probe
            else "drive" if self.pass_through else "turn_to_travel"
        )
        self.deadline = now + self.timeout_s
        self.clear_since = None
        self.failed_reason = ""
        self.final_settle_since = None
        self._reset_tracking_filter()
        self.blocked_since = (
            now - self.settings["obstacle_probe_after_s"]
            if initial_probe else None
        )
        self.obstacle_probe_attempts = 0
        self.probe_sides_tried = set()
        self.probe_side = ""
        self.probe_heading = None
        self.probe_origin = None
        self.probe_hold_origin = None
        self.probe_hold_distance_used = 0.0
        self.cross_track_retries = 0
        self._reset_motion_progress()
        if initial_probe:
            return self._zero(
                self.phase,
                "start is blocked; selecting the clearer side for a recovery probe",
            )
        return self._zero(self.phase, "turning to the straight-line heading")

    def cancel(self):
        self.phase = "cancelled"
        self.clear_since = None
        self.blocked_since = None
        self.probe_heading = None
        self.probe_origin = None
        self.probe_hold_origin = None
        self.probe_hold_distance_used = 0.0
        self.failed_reason = "straight navigation cancelled"
        self.final_settle_since = None
        self._reset_tracking_filter()
        self._reset_motion_progress()
        return self._zero(self.phase, self.failed_reason, terminal=True)

    def _angular(self, error):
        if abs(error) <= self.settings["yaw_tolerance_rad"]:
            return 0.0
        maximum = self.settings["angular_speed_radps"]
        magnitude = min(maximum, max(min(0.08, maximum), 1.5 * abs(error)))
        return math.copysign(magnitude, error)

    def _tracking_angular(self, error, yaw_rate):
        if (abs(error) <= self.settings["yaw_tolerance_rad"]
                and abs(yaw_rate) <= 0.05):
            return 0.0
        command = (
            self.settings["tracking_heading_gain"] * error
            - self.settings["tracking_yaw_damping_gain"] * yaw_rate
        )
        if command == 0.0 or command * error < 0.0:
            return 0.0
        minimum = self.settings["tracking_min_angular_speed_radps"]
        if abs(command) < minimum:
            command = math.copysign(minimum, command)
        maximum = self.settings["angular_speed_radps"]
        return max(-maximum, min(maximum, command))

    def _approach_speed(self, remaining_m):
        braking_distance = max(
            0.0, remaining_m - self.settings["position_tolerance_m"])
        braking_speed = math.sqrt(
            2.0 * self.settings["approach_decel_mps2"] * braking_distance)
        return max(
            self.settings["approach_min_speed_mps"],
            min(self.settings["linear_speed_mps"], braking_speed),
        )

    def _reset_motion_progress(self):
        self._motion_kind = ""
        self._motion_ref_value = None
        self._motion_since = 0.0
        self._last_yaw = None
        self._yaw_accum = 0.0

    def _reset_tracking_filter(self):
        self._tracking_last_yaw = None
        self._tracking_last_time = None
        self._tracking_yaw_rate = 0.0

    def _estimate_yaw_rate(self, pose, now):
        yaw = normalize_angle(pose["yaw"])
        if self._tracking_last_yaw is None or self._tracking_last_time is None:
            self._tracking_last_yaw = yaw
            self._tracking_last_time = now
            self._tracking_yaw_rate = 0.0
            return 0.0
        dt = now - self._tracking_last_time
        if dt <= 0.0 or dt > 0.5:
            self._tracking_last_yaw = yaw
            self._tracking_last_time = now
            self._tracking_yaw_rate = 0.0
            return 0.0
        raw_rate = normalize_angle(yaw - self._tracking_last_yaw) / dt
        self._tracking_yaw_rate = (
            0.30 * raw_rate + 0.70 * self._tracking_yaw_rate)
        self._tracking_last_yaw = yaw
        self._tracking_last_time = now
        return self._tracking_yaw_rate

    def _replace_plan_from_pose(self, pose):
        self.plan = build_straight_plan(
            pose,
            {
                "x": self.plan.target_x,
                "y": self.plan.target_y,
                "yaw": self.plan.target_yaw,
            },
        )
        self.clear_since = None
        self.blocked_since = None
        self.probe_heading = None
        self.probe_origin = None
        self.probe_hold_origin = None
        self.probe_hold_distance_used = 0.0
        self.final_settle_since = None
        self._reset_tracking_filter()
        self._reset_motion_progress()

    def _start_obstacle_probe(
            self, pose, probe_left_clear, probe_right_clear,
            probe_left_clearance_m=0.0, probe_right_clearance_m=0.0):
        if not self.settings["obstacle_probe_enabled"]:
            return False
        if self.obstacle_probe_attempts >= self.settings["obstacle_probe_attempt_limit"]:
            return False
        candidates = []
        if probe_left_clear and "left" not in self.probe_sides_tried:
            candidates.append((
                "left",
                self.settings["obstacle_probe_angle_rad"],
                float(probe_left_clearance_m),
            ))
        if probe_right_clear and "right" not in self.probe_sides_tried:
            candidates.append((
                "right",
                -self.settings["obstacle_probe_angle_rad"],
                float(probe_right_clearance_m),
            ))
        if not candidates:
            return False
        candidates.sort(
            key=lambda item: (
                -item[2],
                abs(normalize_angle(
                    pose["yaw"] + item[1] - self.plan.travel_yaw)),
            )
        )
        self.probe_side, offset, _ = candidates[0]
        self.probe_heading = normalize_angle(pose["yaw"] + offset)
        self.probe_origin = None
        self.probe_hold_origin = None
        self.probe_hold_distance_used = 0.0
        self.obstacle_probe_attempts += 1
        self.probe_sides_tried.add(self.probe_side)
        self.phase = "probe_turn"
        self._reset_motion_progress()
        return True

    def _motion_failure(self, pose, progress, linear_x, angular_z, now):
        moving_linearly = abs(linear_x) > 1e-6
        moving_angularly = abs(angular_z) > 1e-6
        if not moving_linearly and not moving_angularly:
            self._reset_motion_progress()
            return ""
        kind = "linear" if moving_linearly else "yaw"
        if kind != self._motion_kind or self._motion_ref_value is None:
            self._motion_kind = kind
            self._motion_ref_value = progress["along_track_m"]
            self._motion_since = now
            self._last_yaw = pose["yaw"]
            self._yaw_accum = 0.0
            return ""

        if kind == "linear":
            moved = progress["along_track_m"] - self._motion_ref_value
            if moved >= self.settings["min_linear_progress_m"]:
                self._motion_ref_value = progress["along_track_m"]
                self._motion_since = now
                return ""
            if now - self._motion_since >= self.settings["stuck_window_s"]:
                return (
                    f"commanded forward motion for {now - self._motion_since:.1f}s "
                    f"but moved only {moved:.3f} m"
                )
            return ""

        self._yaw_accum += normalize_angle(pose["yaw"] - self._last_yaw)
        self._last_yaw = pose["yaw"]
        if abs(self._yaw_accum) >= self.settings["min_yaw_progress_rad"]:
            self._motion_ref_value = progress["along_track_m"]
            self._motion_since = now
            self._yaw_accum = 0.0
            return ""
        if now - self._motion_since >= self.settings["stuck_window_s"]:
            return (
                f"commanded rotation for {now - self._motion_since:.1f}s "
                f"but measured only {abs(self._yaw_accum):.3f} rad"
            )
        return ""

    def _finalize(self, result, pose, progress, now):
        if result.terminal:
            self._reset_motion_progress()
            return result
        failure = self._motion_failure(
            pose, progress, result.linear_x, result.angular_z, now)
        if not failure:
            return result
        self.phase = "failed"
        self.failed_reason = failure
        self._reset_motion_progress()
        return self._zero(self.phase, failure, terminal=True)

    def tick(self, pose, *, pose_age_s, costmap_age_s,
             rotation_clear, segment_clear, now=None,
             probe_left_clear=False, probe_right_clear=False,
             probe_left_clearance_m=0.0, probe_right_clearance_m=0.0,
             rejoin_clear=True):
        now = time.monotonic() if now is None else float(now)
        if self.plan is None or self.phase == "idle":
            return self._zero("idle", "straight navigation is not active")
        if self.phase in self.TERMINAL_PHASES:
            return self._zero(self.phase, self.failed_reason or self.phase, terminal=True)
        if now >= self.deadline:
            self.phase = "failed"
            self.failed_reason = f"straight navigation exceeded {self.timeout_s:.1f}s"
            return self._zero(self.phase, self.failed_reason, terminal=True)

        try:
            pose_age_s = float(pose_age_s)
            costmap_age_s = float(costmap_age_s)
        except (TypeError, ValueError, OverflowError):
            return self._zero("wait_for_safety", "invalid safety timestamps")
        if (pose is None or not math.isfinite(pose_age_s)
                or pose_age_s > self.settings["pose_timeout_s"]):
            return self._zero("wait_for_pose", "fresh map-frame pose is unavailable")
        if (not math.isfinite(costmap_age_s)
                or costmap_age_s > self.settings["costmap_timeout_s"]):
            return self._zero("wait_for_costmap", "fresh global costmap is unavailable")

        try:
            progress = straight_plan_progress(self.plan, pose)
        except (KeyError, TypeError, ValueError, OverflowError):
            return self._zero("wait_for_pose", "map-frame pose is invalid")

        def done(result):
            return self._finalize(result, pose, progress, now)

        def guard_cross_track():
            cross_track = abs(progress["cross_track_m"])
            if cross_track <= self.settings["max_cross_track_m"]:
                return None
            retry_limit = self.settings["cross_track_retry_limit"]
            # Rebuild only for a marginal excursion. A large error more
            # likely means localization drift or an unsafe actual offset.
            retry_window = 1.25 * self.settings["max_cross_track_m"]
            if (self.cross_track_retries < retry_limit
                    and cross_track <= retry_window):
                self.cross_track_retries += 1
                excessive = progress["cross_track_m"]
                self._replace_plan_from_pose(pose)
                self.phase = "turn_to_travel"
                return done(self._zero(
                    self.phase,
                    f"cross-track error {excessive:+.3f} m exceeded "
                    f"{self.settings['max_cross_track_m']:.3f} m; "
                    f"stopped and rebuilt the path from the current pose",
                ))
            self.phase = "failed"
            self.failed_reason = (
                f"straight-line cross-track error {progress['cross_track_m']:+.3f} m "
                f"exceeded {self.settings['max_cross_track_m']:.3f} m")
            return done(self._zero(
                self.phase, self.failed_reason, terminal=True))

        if self.phase == "turn_to_travel":
            if not rotation_clear:
                return done(self._zero(
                    "wait_for_rotation", "rotation sweep is not confirmed clear"))
            angular = self._angular(progress["travel_yaw_error_rad"])
            if angular == 0.0:
                self._reset_tracking_filter()
                self.phase = "drive"
                return done(self._zero(self.phase, "aligned with the straight path"))
            return done(StraightMotion(
                0.0, angular, self.phase,
                f"aligning with straight path: {progress['travel_yaw_error_rad']:+.3f} rad",
            ))

        if self.phase == "wait_for_clear":
            # Lateral offset accumulated while avoiding a dynamic obstruction
            # must not terminate the whole route. Once the path clears, the
            # plan is rebuilt from the current pose below.
            if not segment_clear:
                self.clear_since = None
                if self.blocked_since is None:
                    self.blocked_since = now
                blocked_for_s = now - self.blocked_since
                if (blocked_for_s >= self.settings["obstacle_probe_after_s"]
                        and self._start_obstacle_probe(
                            pose,
                            probe_left_clear,
                            probe_right_clear,
                            probe_left_clearance_m,
                            probe_right_clearance_m,
                        )):
                    return done(self._zero(
                        self.phase,
                        f"path stayed blocked for {blocked_for_s:.1f}s; "
                        f"probing {self.probe_side} corridor",
                    ))
                return done(self._zero(
                    self.phase, "path is blocked; waiting for clear space"))
            self.clear_since = now if self.clear_since is None else self.clear_since
            self.blocked_since = None
            if now - self.clear_since < self.settings["obstacle_clear_hold_s"]:
                return done(self._zero(
                    self.phase,
                    "path is clear; confirming stability before resuming",
                ))
            self._replace_plan_from_pose(pose)
            self.phase = (
                "turn_to_final"
                if self.plan.distance_m <= self.settings["position_tolerance_m"]
                else "turn_to_travel"
            )
            self.clear_since = None
            self.obstacle_probe_attempts = 0
            self.probe_sides_tried.clear()
            self._reset_tracking_filter()
            return done(self._zero(
                self.phase, "path remained clear; resuming straight motion"))

        if self.phase == "probe_turn":
            if not rotation_clear:
                return done(self._zero(
                    self.phase, "probe rotation sweep is not confirmed clear"))
            error = normalize_angle(self.probe_heading - pose["yaw"])
            angular = self._angular(error)
            if angular == 0.0:
                self.phase = "probe_drive"
                if self.probe_origin is None:
                    self.probe_origin = {"x": pose["x"], "y": pose["y"]}
                self._reset_motion_progress()
                return done(self._zero(
                    self.phase,
                    f"{self.probe_side} probe corridor clear; starting a short nudge",
                ))
            return done(StraightMotion(
                0.0,
                angular,
                self.phase,
                f"turning to {self.probe_side} probe heading: {error:+.3f} rad",
            ))

        if self.phase == "probe_drive":
            if self.probe_origin is None:
                self.phase = "failed"
                self.failed_reason = "obstacle probe origin is unavailable"
                return done(self._zero(
                    self.phase, self.failed_reason, terminal=True))
            probe_dx = pose["x"] - self.probe_origin["x"]
            probe_dy = pose["y"] - self.probe_origin["y"]
            nudge_progress = (
                math.cos(self.probe_heading) * probe_dx
                + math.sin(self.probe_heading) * probe_dy
            )
            probe_cross_track = (
                -math.sin(self.probe_heading) * probe_dx
                + math.cos(self.probe_heading) * probe_dy
            )
            remaining = math.hypot(
                self.plan.target_x - pose["x"],
                self.plan.target_y - pose["y"],
            )
            if remaining <= self.settings["position_tolerance_m"]:
                self._replace_plan_from_pose(pose)
                self.phase = "turn_to_final"
                return done(self._zero(
                    self.phase,
                    "obstacle probe reached the target tolerance; stopping the nudge",
                ))
            if abs(probe_cross_track) > self.settings["obstacle_probe_max_cross_track_m"]:
                self._replace_plan_from_pose(pose)
                self.phase = "wait_for_clear"
                self.blocked_since = now
                self.probe_origin = None
                self._reset_motion_progress()
                return done(self._zero(
                    self.phase,
                    f"{self.probe_side} probe lateral error "
                    f"{probe_cross_track:+.3f} m exceeded "
                    f"{self.settings['obstacle_probe_max_cross_track_m']:.3f} m; stopping",
                ))
            if not segment_clear:
                self._replace_plan_from_pose(pose)
                self.phase = "wait_for_clear"
                self.blocked_since = now
                self.probe_origin = None
                self._reset_motion_progress()
                return done(self._zero(
                    self.phase,
                    f"{self.probe_side} probe corridor became blocked; stopping",
                ))
            if nudge_progress >= self.settings["obstacle_probe_nudge_m"]:
                self.probe_hold_origin = {"x": pose["x"], "y": pose["y"]}
                self.probe_hold_distance_used = 0.0
                self.phase = "probe_hold"
                self._reset_motion_progress()
                return done(self._zero(
                    self.phase,
                    "obstacle probe nudge completed; holding the side corridor",
                ))
            error = normalize_angle(self.probe_heading - pose["yaw"])
            if abs(error) > self.settings["obstacle_probe_max_heading_error_rad"]:
                self.phase = "probe_turn"
                return done(self._zero(
                    self.phase,
                    f"{self.probe_side} probe heading drifted by {error:+.3f} rad; stopping to realign",
                ))
            return done(StraightMotion(
                self.settings["obstacle_probe_speed_mps"],
                self._angular(error),
                self.phase,
                f"{self.probe_side} probe nudge: "
                f"{nudge_progress:.2f}/{self.settings['obstacle_probe_nudge_m']:.2f} m",
            ))

        if self.phase == "probe_hold":
            if self.probe_hold_origin is None:
                self.phase = "failed"
                self.failed_reason = "obstacle probe hold origin is unavailable"
                return done(self._zero(
                    self.phase, self.failed_reason, terminal=True))
            if not segment_clear:
                self.phase = "wait_for_clear"
                self.blocked_since = now
                self.probe_origin = None
                self.probe_hold_origin = None
                self.probe_hold_distance_used = 0.0
                self._reset_motion_progress()
                return done(self._zero(
                    self.phase,
                    f"{self.probe_side} hold corridor became blocked; stopping",
                ))
            hold_dx = pose["x"] - self.probe_hold_origin["x"]
            hold_dy = pose["y"] - self.probe_hold_origin["y"]
            hold_progress = (
                math.cos(self.probe_heading) * hold_dx
                + math.sin(self.probe_heading) * hold_dy
            )
            hold_cross_track = (
                -math.sin(self.probe_heading) * hold_dx
                + math.cos(self.probe_heading) * hold_dy
            )
            if abs(hold_cross_track) > self.settings["obstacle_probe_max_cross_track_m"]:
                self._replace_plan_from_pose(pose)
                self.phase = "wait_for_clear"
                self.blocked_since = now
                self.probe_origin = None
                self.probe_hold_origin = None
                self.probe_hold_distance_used = 0.0
                self._reset_motion_progress()
                return done(self._zero(
                    self.phase,
                    f"{self.probe_side} hold lateral error "
                    f"{hold_cross_track:+.3f} m exceeded "
                    f"{self.settings['obstacle_probe_max_cross_track_m']:.3f} m; stopping",
                ))
            if hold_progress >= self.settings["obstacle_probe_hold_m"]:
                if not rejoin_clear:
                    next_search_distance = (
                        self.probe_hold_distance_used
                        + self.settings["obstacle_probe_hold_m"]
                    )
                    if next_search_distance <= self.settings["obstacle_probe_search_max_m"]:
                        self.probe_hold_distance_used = next_search_distance
                        self.probe_hold_origin = {
                            "x": pose["x"],
                            "y": pose["y"],
                        }
                        self._reset_motion_progress()
                        return done(self._zero(
                            self.phase,
                            "rejoin corridor is blocked; continuing side search",
                        ))
                    self._replace_plan_from_pose(pose)
                    self.phase = "wait_for_clear"
                    self.blocked_since = now
                    self.probe_origin = None
                    self.probe_hold_origin = None
                    self.probe_hold_distance_used = 0.0
                    self._reset_motion_progress()
                    return done(self._zero(
                        self.phase,
                        "side hold completed but original target corridor is still blocked",
                    ))
                self._replace_plan_from_pose(pose)
                if self.plan.distance_m <= self.settings["position_tolerance_m"]:
                    self.phase = "turn_to_final"
                else:
                    self.phase = "turn_to_travel"
                return done(self._zero(
                    self.phase,
                    "side hold completed; rejoin corridor is clear",
                ))
            error = normalize_angle(self.probe_heading - pose["yaw"])
            if abs(error) > self.settings["obstacle_probe_max_heading_error_rad"]:
                self._replace_plan_from_pose(pose)
                self.phase = "wait_for_clear"
                self.blocked_since = now
                self.probe_origin = None
                self.probe_hold_origin = None
                self.probe_hold_distance_used = 0.0
                self._reset_motion_progress()
                return done(self._zero(
                    self.phase,
                    f"{self.probe_side} hold heading drifted by {error:+.3f} rad; stopping",
                ))
            return done(StraightMotion(
                self.settings["obstacle_probe_speed_mps"],
                self._angular(error),
                self.phase,
                f"{self.probe_side} hold: "
                f"{hold_progress:.2f}/{self.settings['obstacle_probe_hold_m']:.2f} m",
            ))

        if self.phase == "drive":
            if progress["along_track_m"] > self.plan.distance_m + self.settings["position_tolerance_m"]:
                self.phase = "failed"
                self.failed_reason = "straight-line target was overshot"
                return done(self._zero(
                    self.phase, self.failed_reason, terminal=True))
            if not segment_clear:
                self.phase = "wait_for_clear"
                self.clear_since = None
                self.blocked_since = now
                self.obstacle_probe_attempts = 0
                self.probe_sides_tried.clear()
                return done(self._zero(self.phase, "path became blocked; stopping"))
            guard_result = guard_cross_track()
            if guard_result is not None:
                return guard_result
            if progress["remaining_m"] <= self.settings["position_tolerance_m"]:
                if self.pass_through:
                    self.phase = "completed"
                    self.failed_reason = "pass-through waypoint reached"
                    return done(self._zero(
                        self.phase, self.failed_reason, terminal=True))
                self.phase = "turn_to_final"
                return done(self._zero(self.phase, "straight segment complete"))
            # Feed lateral displacement back into the heading target.  Heading
            # error alone cannot recover a robot that is parallel to, but
            # offset from, the planned line.
            cross_track = progress["cross_track_m"]
            tracking_yaw = normalize_angle(
                self.plan.travel_yaw
                - math.atan2(
                    cross_track,
                    max(
                        self.settings["tracking_lookahead_m"],
                        self.settings["linear_speed_mps"],
                    ),
                )
            )
            base_heading_error = progress["travel_yaw_error_rad"]
            if abs(base_heading_error) > math.radians(30.0):
                self.phase = "turn_to_travel"
                return done(self._zero(
                    self.phase,
                    f"straight-line heading drifted by {base_heading_error:+.3f} rad; stopping to realign",
                ))
            heading_error = normalize_angle(tracking_yaw - pose["yaw"])
            yaw_rate = self._estimate_yaw_rate(pose, now)
            return done(StraightMotion(
                self._approach_speed(progress["remaining_m"]),
                self._tracking_angular(heading_error, yaw_rate),
                self.phase,
                f"driving straight; {progress['remaining_m']:.2f} m remaining",
            ))

        if self.phase == "turn_to_final":
            if not rotation_clear:
                return done(self._zero(
                    "wait_for_rotation", "final rotation sweep is not clear"))
            angular = self._angular(progress["final_yaw_error_rad"])
            if angular != 0.0:
                self.final_settle_since = None
                return done(StraightMotion(
                    0.0, angular, self.phase,
                    f"aligning final yaw: {progress['final_yaw_error_rad']:+.3f} rad",
                ))
            self.phase = "settle_final"
            self.final_settle_since = now
            return done(self._zero(
                self.phase,
                "final yaw is within tolerance; settling",
            ))

        if self.phase == "settle_final":
            if abs(progress["final_yaw_error_rad"]) > self.settings["yaw_tolerance_rad"]:
                self.phase = "turn_to_final"
                self.final_settle_since = None
                return done(self._zero(
                    self.phase,
                    "final yaw moved outside tolerance; correcting",
                ))
            if now - self.final_settle_since < self.settings["final_settle_s"]:
                return done(self._zero(
                    self.phase,
                    "final yaw stable; waiting for settle hold",
                ))
            self.phase = "completed"
            self.failed_reason = "straight navigation completed"
            return done(self._zero(
                self.phase, self.failed_reason, terminal=True))

        unsupported = self.phase
        self.phase = "failed"
        self.failed_reason = f"unsupported straight-navigation phase: {unsupported}"
        return self._zero(self.phase, self.failed_reason, terminal=True)


def _costmap_layout(message):
    """Return width, height, resolution, origin and data for a costmap."""
    info = getattr(message, 'info', None)
    if info is not None:
        width_source = getattr(info, 'width', None)
        height_source = getattr(info, 'height', None)
        resolution_source = getattr(info, 'resolution', None)
        origin_pose = getattr(getattr(info, 'origin', None), 'position', None)
    else:
        metadata = getattr(message, 'metadata', None)
        if metadata is None:
            return None, 'invalid_costmap_dimensions'
        width_source = getattr(metadata, 'size_x', None)
        height_source = getattr(metadata, 'size_y', None)
        resolution_source = getattr(metadata, 'resolution', None)
        origin_pose = getattr(getattr(metadata, 'origin', None), 'position', None)

    try:
        width = int(width_source)
        height = int(height_source)
        resolution = float(resolution_source)
        origin_x = float(origin_pose.x)
        origin_y = float(origin_pose.y)
    except (TypeError, ValueError, OverflowError):
        return None, 'invalid_costmap_dimensions'
    if width <= 0 or height <= 0:
        return None, 'invalid_costmap_dimensions'
    if not all(math.isfinite(value) for value in (resolution, origin_x, origin_y)):
        return None, 'invalid_costmap_resolution'
    if resolution <= 0.0:
        return None, 'invalid_costmap_resolution'
    data = getattr(message, 'data', None)
    try:
        if data is None or len(data) < width * height:
            return None, 'invalid_costmap_dimensions'
    except (TypeError, OverflowError):
        return None, 'invalid_costmap_dimensions'
    return (width, height, resolution, origin_x, origin_y, data), ''


def costmap_cost_at(message, x, y):
    """Return one costmap cell as (cost, reason)."""
    layout, reason = _costmap_layout(message)
    if reason:
        return None, reason
    return _costmap_cost_from_layout(layout, x, y)


def _costmap_cost_from_layout(layout, x, y):
    """Return one cell from an already validated costmap layout."""
    width, height, resolution, origin_x, origin_y, data = layout
    x = float(x)
    y = float(y)
    if not math.isfinite(x) or not math.isfinite(y):
        return None, "invalid_costmap_query"
    col = math.floor((x - origin_x) / resolution)
    row = math.floor((y - origin_y) / resolution)
    if not (0 <= col < width and 0 <= row < height):
        return None, "outside_costmap"
    return int(data[row * width + col]), ""


def nav2_obstacle_settings(config):
    """Validate the Nav2 forward-obstacle hold policy."""
    raw = (config or {}).get('nav2_obstacle_gate') or {}
    if not isinstance(raw, dict):
        raise ValueError('nav2_obstacle_gate must be an object')
    enabled = raw.get('enabled', False)
    if type(enabled) is not bool:
        raise ValueError('nav2_obstacle_gate.enabled must be a boolean')
    numeric = {
        'front_edge_m': ('front_edge_m', 0.40, 0.10, 1.00),
        'lookahead_m': ('lookahead_m', 1.50, 0.20, 5.00),
        'half_width_m': ('half_width_m', 0.40, 0.10, 1.00),
        'footprint_half_length_m': (
            'footprint_half_length_m', 0.225, 0.10, 0.50),
        'footprint_half_width_m': (
            'footprint_half_width_m', 0.325, 0.10, 0.50),
        'hold_s': ('hold_s', 5.0, 0.50, 30.0),
        'clear_reset_s': ('clear_reset_s', 2.0, 0.20, 10.0),
        'cost_threshold': ('cost_threshold', 90, 1, 100),
        'max_attempts': ('max_attempts', 5, 1, 20),
        'escape_cost_threshold': ('escape_cost_threshold', 95, 1, 100),
        'escape_scan_step_deg': ('escape_scan_step_deg', 15.0, 5.0, 45.0),
        'escape_shift_m': ('escape_shift_m', 0.15, 0.05, 0.40),
        'escape_step_m': ('escape_step_m', 0.30, 0.05, 0.60),
        'escape_speed_mps': ('escape_speed_mps', 0.15, 0.01, 0.15),
        'escape_angular_radps': ('escape_angular_radps', 0.20, 0.05, 0.40),
        'escape_max_s': ('escape_max_s', 5.0, 0.50, 15.0),
        'rotation_escape_shift_m': (
            'rotation_escape_shift_m', 0.60, 0.10, 1.00),
        'rotation_escape_attempt_limit': (
            'rotation_escape_attempt_limit', 2, 1, 5),
    }
    result = {'enabled': enabled}
    for name, (key, default, minimum, maximum) in numeric.items():
        value = raw.get(key, default)
        if isinstance(value, bool):
            raise ValueError(f'nav2_obstacle_gate.{key} must be numeric')
        integer_keys = {'max_attempts', 'rotation_escape_attempt_limit'}
        if name in integer_keys:
            try:
                numeric_value = int(value)
            except (TypeError, ValueError, OverflowError) as exc:
                raise ValueError(f'nav2_obstacle_gate.{key} must be an integer') from exc
            if float(value) != numeric_value:
                raise ValueError(f'nav2_obstacle_gate.{key} must be an integer')
        else:
            try:
                numeric_value = float(value)
            except (TypeError, ValueError, OverflowError) as exc:
                raise ValueError(f'nav2_obstacle_gate.{key} must be numeric') from exc
        if not math.isfinite(numeric_value) or not minimum <= numeric_value <= maximum:
            raise ValueError(
                f'nav2_obstacle_gate.{key} must be between {minimum} and {maximum}'
            )
        result[name] = numeric_value
    return result


def nav2_path_preflight_settings(config):
    """Validate Nav2 position-path preflight and bounded replanning."""
    raw = (config or {}).get('nav2_path_preflight') or {}
    if not isinstance(raw, dict):
        raise ValueError('nav2_path_preflight must be an object')
    enabled = raw.get('enabled', True)
    if type(enabled) is not bool:
        raise ValueError('nav2_path_preflight.enabled must be a boolean')
    planner_id = str(
        raw.get('planner_id', 'GridBased_SmacPlanner2D_Planner')).strip()
    if not planner_id or any(char.isspace() for char in planner_id):
        raise ValueError(
            'nav2_path_preflight.planner_id must be a non-empty token')
    numeric = {
        'max_attempts': ('max_attempts', 5, 1, 20),
        'retry_hold_s': ('retry_hold_s', 1.0, 0.0, 10.0),
        'request_timeout_s': ('request_timeout_s', 5.0, 1.0, 30.0),
        'cost_threshold': ('cost_threshold', 95, 1, 100),
        'collision_cost_threshold': (
            'collision_cost_threshold', 254, 1, 255),
        'clearance_margin_m': ('clearance_margin_m', 0.0, 0.0, 0.20),
        'sample_step_m': ('sample_step_m', 0.05, 0.02, 0.20),
        'rotation_step_deg': ('rotation_step_deg', 5.0, 1.0, 15.0),
    }
    result = {'enabled': enabled, 'planner_id': planner_id}
    for name, (key, default, minimum, maximum) in numeric.items():
        value = raw.get(key, default)
        if isinstance(value, bool):
            raise ValueError(f'nav2_path_preflight.{key} must be numeric')
        try:
            numeric_value = int(value) if name == 'max_attempts' else float(value)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(
                f'nav2_path_preflight.{key} must be numeric') from exc
        if name == 'max_attempts' and float(value) != numeric_value:
            raise ValueError(
                'nav2_path_preflight.max_attempts must be an integer')
        if (not math.isfinite(numeric_value)
                or not minimum <= numeric_value <= maximum):
            raise ValueError(
                f'nav2_path_preflight.{key} must be between '
                f'{minimum} and {maximum}')
        result[name] = numeric_value
    result['rotation_step_rad'] = math.radians(
        result.pop('rotation_step_deg'))
    return result


def nav2_final_position_settings(config):
    """Validate final-position rechecks before declaring Nav2 arrival."""
    raw = (config or {}).get('nav2_final_position') or {}
    if not isinstance(raw, dict):
        raise ValueError('nav2_final_position must be an object')
    try:
        tolerance_m = float(raw.get('tolerance_m', 0.20))
        correction_limit_raw = raw.get('correction_limit', 10)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(
            'nav2_final_position numeric values are invalid') from exc
    if isinstance(correction_limit_raw, bool):
        raise ValueError(
            'nav2_final_position.correction_limit must be an integer')
    try:
        correction_limit = int(correction_limit_raw)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(
            'nav2_final_position.correction_limit must be an integer') from exc
    if float(correction_limit_raw) != correction_limit:
        raise ValueError(
            'nav2_final_position.correction_limit must be an integer')
    if not math.isfinite(tolerance_m) or not 0.02 <= tolerance_m <= 0.50:
        raise ValueError(
            'nav2_final_position.tolerance_m must be between 0.02 and 0.50')
    if not 0 <= correction_limit <= 20:
        raise ValueError(
            'nav2_final_position.correction_limit must be between 0 and 20')
    return {
        'tolerance_m': tolerance_m,
        'correction_limit': correction_limit,
    }


def estop_state_from_diagnostics(message):
    """Return (active, detail) from the vendor /hardware_states message."""
    normal_values = {'', '0', 'false', 'normal', 'ok', 'released', '正常'}
    for status in getattr(message, 'status', ()) or ():
        name = str(getattr(status, 'name', '') or '')
        message_text = str(getattr(status, 'message', '') or '')
        lowered_name = name.lower()
        if ('emergency stop' not in lowered_name
                and '急停' not in name
                and '紧急停止' not in name):
            continue
        values = {}
        for item in getattr(status, 'values', ()) or ():
            key = str(getattr(item, 'key', '') or '').strip()
            value = str(getattr(item, 'value', '') or '').strip()
            if key:
                values[key] = value
        try:
            level = int(getattr(status, 'level', 0))
        except (TypeError, ValueError, OverflowError):
            level = 0
        button = values.get('stop_button_status')
        active = level != 0
        if button is not None:
            active = active or button.lower() not in normal_values
        elif message_text:
            lowered_message = message_text.lower()
            active = active or (
                message_text not in normal_values
                and lowered_message not in normal_values
                and '正常' not in message_text
            )
        detail = button or message_text or name
        return bool(active), detail
    return False, ''


def circular_footprint_clear(message, pose, radius, threshold):
    """Check a conservative circular footprint against raw obstacle costs."""
    layout, reason = _costmap_layout(message)
    if reason:
        return False
    resolution = max(layout[2], 0.01)
    step = max(resolution, 0.05)
    count = max(12, int(math.ceil(2.0 * math.pi * radius / step)))
    for index in range(count):
        angle = 2.0 * math.pi * index / count
        x = float(pose['x']) + math.cos(angle) * radius
        y = float(pose['y']) + math.sin(angle) * radius
        cost, reason = _costmap_cost_from_layout(layout, x, y)
        if reason or cost < 0 or cost == 255 or cost >= threshold:
            return False
    return True


def rectangular_footprint_clear(
        message, pose, half_length, half_width, threshold,
        allow_unknown=False):
    """Check a rotated rectangular footprint against raw obstacle costs."""
    layout, reason = _costmap_layout(message)
    if reason:
        return False
    resolution = max(layout[2], 0.01)
    step = max(resolution, 0.05)
    x_count = max(2, int(math.ceil(half_length * 2.0 / step)))
    y_count = max(2, int(math.ceil(half_width * 2.0 / step)))
    cos_yaw = math.cos(float(pose['yaw']))
    sin_yaw = math.sin(float(pose['yaw']))
    for x_index in range(x_count + 1):
        local_x = -half_length + 2.0 * half_length * x_index / x_count
        for y_index in range(y_count + 1):
            local_y = -half_width + 2.0 * half_width * y_index / y_count
            x = float(pose['x']) + cos_yaw * local_x - sin_yaw * local_y
            y = float(pose['y']) + sin_yaw * local_x + cos_yaw * local_y
            cost, reason = _costmap_cost_from_layout(layout, x, y)
            if reason or cost < 0:
                return False
            if cost == 255:
                if not allow_unknown:
                    return False
                continue
            if cost >= threshold:
                return False
    return True


def rotation_sweep_clear(message, pose, target_yaw, half_length, half_width,
                         threshold, max_step_rad, allow_unknown=False):
    """Check the shortest in-place rotation from the current to target yaw."""
    delta = normalize_angle(float(target_yaw) - float(pose['yaw']))
    count = max(1, int(math.ceil(abs(delta) / max_step_rad)))
    for index in range(count + 1):
        sample = {
            'x': float(pose['x']),
            'y': float(pose['y']),
            'yaw': normalize_angle(
                float(pose['yaw']) + delta * index / count),
        }
        if not rectangular_footprint_clear(
                message, sample, half_length, half_width, threshold,
                allow_unknown=allow_unknown):
            return False, sample
    return True, None


def validate_nav2_path(path, costmap, start_pose, final_yaw, half_length,
                       half_width, threshold, sample_step_m, rotation_step_rad):
    """Validate a position path and its in-place rotation phases."""
    path_frame = str(getattr(getattr(path, 'header', None), 'frame_id', '')
                     or '').lstrip('/')
    if path_frame and path_frame != 'map':
        return False, f'path frame is {path_frame}, expected map', None
    costmap_frame = str(
        getattr(getattr(costmap, 'header', None), 'frame_id', '')
        or '').lstrip('/')
    if costmap_frame != 'map':
        return False, 'raw global costmap is not in the map frame', None

    points = []
    for index, stamped_pose in enumerate(getattr(path, 'poses', ()) or ()):
        pose = getattr(getattr(stamped_pose, 'pose', None), 'position', None)
        try:
            x = float(pose.x)
            y = float(pose.y)
        except (AttributeError, TypeError, ValueError, OverflowError):
            return False, f'path pose {index} is invalid', None
        if not math.isfinite(x) or not math.isfinite(y):
            return False, f'path pose {index} is not finite', None
        if not points or math.hypot(x - points[-1][0], y - points[-1][1]) > 1e-6:
            points.append((x, y))
    if len(points) < 2:
        return False, 'position path has fewer than two distinct poses', None

    first_yaw = None
    previous_yaw = None
    travelled = 0.0
    for start, end in zip(points, points[1:]):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length = math.hypot(dx, dy)
        if length <= 1e-6:
            continue
        yaw = normalize_angle(math.atan2(dy, dx))
        if first_yaw is None:
            first_yaw = yaw
            clear, blocked = rotation_sweep_clear(
                costmap, start_pose, first_yaw, half_length, half_width,
                threshold, rotation_step_rad, allow_unknown=True)
            if not clear:
                return (
                    False,
                    'start rotation sweep enters high-cost space at '
                    f'({blocked["x"]:.3f}, {blocked["y"]:.3f})',
                    None,
                )
        elif previous_yaw is not None and abs(normalize_angle(
                yaw - previous_yaw)) > 1e-6:
            corner_pose = {
                'x': start[0],
                'y': start[1],
                'yaw': previous_yaw,
            }
            clear, blocked = rotation_sweep_clear(
                costmap, corner_pose, yaw, half_length, half_width,
                threshold, rotation_step_rad, allow_unknown=True)
            if not clear:
                return (
                    False,
                    'corner rotation sweep enters high-cost space at '
                    f'({blocked["x"]:.3f}, {blocked["y"]:.3f})',
                    None,
                )
        samples = max(1, int(math.ceil(length / sample_step_m)))
        for index in range(samples + 1):
            fraction = index / samples
            sample = {
                'x': start[0] + dx * fraction,
                'y': start[1] + dy * fraction,
                'yaw': yaw,
            }
            if not rectangular_footprint_clear(
                    costmap, sample, half_length, half_width, threshold):
                return (
                    False,
                    'path footprint enters high-cost or unknown space at '
                    f'({sample["x"]:.3f}, {sample["y"]:.3f}, '
                    f'{math.degrees(yaw):.1f} deg)',
                    None,
                )
        travelled += length
        previous_yaw = yaw

    if first_yaw is None:
        return False, 'position path has no measurable segment', None
    last_yaw = yaw
    final_pose = {
        'x': points[-1][0],
        'y': points[-1][1],
        'yaw': last_yaw,
    }
    clear, blocked = rotation_sweep_clear(
        costmap, final_pose, final_yaw, half_length, half_width,
        threshold, rotation_step_rad, allow_unknown=True)
    if not clear:
        return (
            False,
            'final rotation sweep enters high-cost space at '
            f'({blocked["x"]:.3f}, {blocked["y"]:.3f})',
            None,
        )
    return True, '', {
        'path_poses': len(points),
        'path_length_m': round(travelled, 3),
        'first_yaw': normalize_angle(first_yaw),
        'final_yaw': normalize_angle(float(final_yaw)),
        'footprint_half_length_m': round(float(half_length), 3),
        'footprint_half_width_m': round(float(half_width), 3),
        'cost_threshold': int(threshold),
        'rotation_unknown_allowed': True,
    }


def orient_nav2_path(path):
    """Return a path whose poses face each segment tangent."""
    oriented = copy(path)
    poses = list(getattr(oriented, 'poses', ()) or ())
    if not poses:
        return oriented
    last_yaw = None
    for index, stamped_pose in enumerate(poses):
        start = getattr(stamped_pose.pose, 'position', None)
        yaw = None
        for next_pose in poses[index + 1:]:
            end = getattr(next_pose.pose, 'position', None)
            dx = float(end.x) - float(start.x)
            dy = float(end.y) - float(start.y)
            if math.hypot(dx, dy) > 1e-6:
                yaw = math.atan2(dy, dx)
                break
        if yaw is None:
            yaw = last_yaw if last_yaw is not None else 0.0
        yaw = normalize_angle(yaw)
        stamped_pose.pose.orientation.z = math.sin(yaw / 2.0)
        stamped_pose.pose.orientation.w = math.cos(yaw / 2.0)
        last_yaw = yaw
    return oriented


def lateral_escape_candidate(local_message, local_pose, settings):
    """Compare left and right raw-clearance windows and pick the clearer side."""
    path_settings = {
        'front_edge_m': 0.0,
        'lookahead_m': settings['escape_shift_m'],
        'half_width_m': settings['half_width_m'],
        'cost_threshold': settings['cost_threshold'],
    }
    candidates = []
    for side, offset in (('left', math.pi / 2.0), ('right', -math.pi / 2.0)):
        pose = dict(local_pose)
        pose['yaw'] = local_pose['yaw'] + offset
        result = forward_obstacle_in_costmap(local_message, pose, path_settings)
        candidates.append({
            'side': side,
            'offset_rad': offset,
            'clearance_m': (
                settings['escape_shift_m']
                if not result['detected']
                else max(0.0, result.get('distance_m', 0.0))
            ),
        })
    if not candidates:
        return None
    selected = max(candidates, key=lambda item: item['clearance_m'])
    if selected['clearance_m'] < settings['escape_shift_m']:
        return None
    return selected


def lateral_translation_clearance(
        local_message, local_pose, side, half_length, half_width,
        threshold, max_shift_m, step_m):
    """Return how far the rectangular footprint can translate sideways."""
    if side not in ('left', 'right'):
        raise ValueError('lateral translation side must be left or right')
    max_shift_m = float(max_shift_m)
    step_m = float(step_m)
    if (not math.isfinite(max_shift_m) or max_shift_m < 0.0
            or not math.isfinite(step_m) or step_m <= 0.0):
        raise ValueError('lateral translation limits must be positive')
    direction = 1.0 if side == 'left' else -1.0
    yaw = float(local_pose['yaw'])
    unit_x = -math.sin(yaw) * direction
    unit_y = math.cos(yaw) * direction
    sample_step = min(0.05, step_m)
    samples = max(1, int(math.ceil(max_shift_m / sample_step)))
    last_clear = 0.0
    for index in range(samples + 1):
        distance = min(max_shift_m, max_shift_m * index / samples)
        sample = {
            'x': float(local_pose['x']) + unit_x * distance,
            'y': float(local_pose['y']) + unit_y * distance,
            'yaw': yaw,
        }
        if not rectangular_footprint_clear(
                local_message, sample, half_length, half_width, threshold):
            break
        last_clear = distance
    return last_clear


def lateral_rotation_escape_candidate(
        local_message, local_pose, half_length, half_width, threshold,
        max_shift_m, step_m):
    """Pick the side with the greatest footprint-safe lateral travel."""
    candidates = []
    for side in ('left', 'right'):
        candidates.append({
            'side': side,
            'clearance_m': lateral_translation_clearance(
                local_message,
                local_pose,
                side,
                half_length,
                half_width,
                threshold,
                max_shift_m,
                step_m,
            ),
        })
    selected = max(candidates, key=lambda item: item['clearance_m'])
    if selected['clearance_m'] < min(0.05, float(step_m)):
        return None
    return selected


def rectangular_footprint_hazard(
        message, pose, half_length, half_width):
    """Score high-cost and unknown cells covered by a rectangular footprint."""
    layout, reason = _costmap_layout(message)
    if reason:
        return float('inf')
    resolution = max(layout[2], 0.01)
    step = max(resolution, 0.05)
    x_count = max(2, int(math.ceil(half_length * 2.0 / step)))
    y_count = max(2, int(math.ceil(half_width * 2.0 / step)))
    cos_yaw = math.cos(float(pose['yaw']))
    sin_yaw = math.sin(float(pose['yaw']))
    hazard = 0
    for x_index in range(x_count + 1):
        local_x = -half_length + 2.0 * half_length * x_index / x_count
        for y_index in range(y_count + 1):
            local_y = -half_width + 2.0 * half_width * y_index / y_count
            x = float(pose['x']) + cos_yaw * local_x - sin_yaw * local_y
            y = float(pose['y']) + sin_yaw * local_x + cos_yaw * local_y
            cost, reason = _costmap_cost_from_layout(layout, x, y)
            if reason or cost < 0 or cost == 255 or cost >= 254:
                hazard += 100
            elif cost >= 253:
                hazard += 20
            elif cost >= 250:
                hazard += 5
            elif cost >= 90:
                hazard += 1
    return hazard


def unsafe_translation_escape_candidate(
        local_message, local_pose, half_length, half_width, threshold,
        scan_step_rad, max_distance_m, sample_step_m=0.05):
    """Find a short translation that exits an already unsafe footprint."""
    start_hazard = rectangular_footprint_hazard(
        local_message, local_pose, half_length, half_width)
    if not math.isfinite(start_hazard) or start_hazard <= 0:
        return None
    max_distance_m = float(max_distance_m)
    sample_step_m = max(0.05, float(sample_step_m))
    scan_step_rad = float(scan_step_rad)
    if (not math.isfinite(scan_step_rad) or scan_step_rad <= 0.0
            or not math.isfinite(max_distance_m) or max_distance_m <= 0.0):
        raise ValueError('unsafe escape search limits are invalid')
    distance_count = max(1, int(math.ceil(max_distance_m / sample_step_m)))
    heading_count = max(8, int(math.ceil(
        2.0 * math.pi / scan_step_rad)))
    candidates = []
    for heading_index in range(heading_count):
        offset = -math.pi + 2.0 * math.pi * heading_index / heading_count
        unit_x = math.cos(float(local_pose['yaw']) + offset)
        unit_y = math.sin(float(local_pose['yaw']) + offset)
        for distance_index in range(1, distance_count + 1):
            distance = min(
                max_distance_m, max_distance_m * distance_index / distance_count)
            sample = {
                'x': float(local_pose['x']) + unit_x * distance,
                'y': float(local_pose['y']) + unit_y * distance,
                'yaw': float(local_pose['yaw']),
            }
            hazard = rectangular_footprint_hazard(
                local_message, sample, half_length, half_width)
            if hazard > start_hazard:
                break
            if rectangular_footprint_clear(
                    local_message,
                    sample,
                    half_length,
                    half_width,
                    threshold):
                candidates.append({
                    'relative_angle': normalize_angle(offset),
                    'translation_x': math.cos(offset),
                    'translation_y': math.sin(offset),
                    'distance_m': distance,
                    'start_hazard': start_hazard,
                })
                break
    if not candidates:
        return None
    return min(
        candidates,
        key=lambda item: (
            item['distance_m'],
            abs(item['relative_angle']),
        ),
    )


def lethal_escape_candidate(
        local_message, local_pose, global_message, map_pose, settings,
        preferred_heading=None):
    """Scan 360 degrees and prefer the clear heading closest to the path."""
    current_cost, reason = costmap_cost_at(
        global_message, map_pose['x'], map_pose['y'])
    if reason or current_cost < settings['escape_cost_threshold']:
        return None
    radius = settings['half_width_m']
    path_settings = {
        'front_edge_m': 0.0,
        'lookahead_m': settings['escape_step_m'],
        'half_width_m': radius,
        'cost_threshold': settings['cost_threshold'],
    }
    candidates = []
    step_deg = settings['escape_scan_step_deg']
    count = max(8, int(round(360.0 / step_deg)))
    if preferred_heading is None:
        preferred_heading = map_pose['yaw']
    for index in range(count):
        offset_rad = -math.pi + 2.0 * math.pi * index / count
        local_heading = local_pose['yaw'] + offset_rad
        local_path = dict(local_pose)
        local_path['yaw'] = local_heading
        path_check = forward_obstacle_in_costmap(
            local_message, local_path, path_settings)
        clearance = (
            settings['escape_step_m']
            if not path_check['detected']
            else max(0.0, path_check.get('distance_m', 0.0))
        )
        target_x = map_pose['x'] + math.cos(map_pose['yaw'] + offset_rad) * settings['escape_step_m']
        target_y = map_pose['y'] + math.sin(map_pose['yaw'] + offset_rad) * settings['escape_step_m']
        target_cost, target_reason = costmap_cost_at(global_message, target_x, target_y)
        if target_reason:
            continue
        candidates.append({
            'heading': normalize_angle(map_pose['yaw'] + offset_rad),
            'target_x': target_x,
            'target_y': target_y,
            'cost': target_cost,
            'offset_rad': offset_rad,
            'clearance_m': clearance,
            'path_error_rad': abs(normalize_angle(
                normalize_angle(map_pose['yaw'] + offset_rad) - preferred_heading)),
        })
    if not candidates:
        return None
    full_path = [
        item for item in candidates
        if item['clearance_m'] >= settings['escape_step_m']
    ]
    if not full_path:
        return None
    return min(
        full_path,
        key=lambda item: (
            item['path_error_rad'],
            item['cost'],
            -item['clearance_m'],
        ),
    )


def nav2_speed_limit_settings(config):
    """Validate the Nav2 cost-based speed limiter."""
    raw = (config or {}).get('nav2_speed_limit') or {}
    if not isinstance(raw, dict):
        raise ValueError('nav2_speed_limit must be an object')
    enabled = raw.get('enabled', False)
    if type(enabled) is not bool:
        raise ValueError('nav2_speed_limit.enabled must be a boolean')
    try:
        threshold = int(raw.get('cost_threshold', 95))
        limited_speed = float(raw.get('speed_limit_mps', 0.15))
        maximum_speed = float(raw.get('max_speed_mps', 0.40))
        lookahead = float(raw.get('lookahead_m', 1.50))
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError('nav2_speed_limit numeric values are invalid') from exc
    if not 0 <= threshold <= 100:
        raise ValueError('nav2_speed_limit.cost_threshold must be in [0, 100]')
    if not 0 < limited_speed <= maximum_speed <= 1.0:
        raise ValueError(
            'nav2_speed_limit requires 0 < speed_limit_mps <= max_speed_mps <= 1')
    if not math.isfinite(lookahead) or not 0 <= lookahead <= 5:
        raise ValueError('nav2_speed_limit.lookahead_m must be in [0, 5]')
    percentage = max(1, min(100, int(round(100 * limited_speed / maximum_speed))))
    topic = str(raw.get('topic', 'speed_limit')).strip()
    if not topic or any(char.isspace() for char in topic):
        raise ValueError('nav2_speed_limit.topic must be a ROS topic name')
    return {
        'enabled': enabled,
        'cost_threshold': threshold,
        'speed_limit_mps': limited_speed,
        'max_speed_mps': maximum_speed,
        'lookahead_m': lookahead,
        'percentage': percentage,
        'topic': topic,
    }


def cost_at_heading(message, pose, threshold, lookahead_m):
    """Return true if the current heading enters a high-cost cell."""
    layout, reason = _costmap_layout(message)
    if reason:
        return False
    resolution = max(layout[2], 0.01)
    step = max(resolution, 0.05)
    count = max(0, int(math.ceil(lookahead_m / step)))
    yaw = float(pose['yaw'])
    c = math.cos(yaw)
    s = math.sin(yaw)
    for index in range(count + 1):
        along = lookahead_m * index / count if count else 0.0
        x = float(pose['x']) + c * along
        y = float(pose['y']) + s * along
        cost, reason = costmap_cost_at(message, x, y)
        if not reason and cost >= threshold:
            return True
    return False


def forward_obstacle_in_costmap(message, robot_pose, settings):
    """Find a high-cost cell in the configured forward rectangle."""
    half_width = float(settings['half_width_m'])
    start = float(settings['front_edge_m'])
    end = start + float(settings['lookahead_m'])
    threshold = int(settings['cost_threshold'])
    layout, reason = _costmap_layout(message)
    if reason:
        return {
            'detected': True,
            'distance_m': 0.0,
            'reason': reason,
        }
    resolution = max(layout[2], 0.01)
    step = max(resolution, 0.05)
    along_count = max(1, int(math.ceil((end - start) / step)))
    lateral_count = max(1, int(math.ceil(half_width / step)))
    pose_x = float(robot_pose['x'])
    pose_y = float(robot_pose['y'])
    pose_yaw = float(robot_pose['yaw'])
    cos_yaw = math.cos(pose_yaw)
    sin_yaw = math.sin(pose_yaw)
    for along_index in range(along_count + 1):
        along = start + (end - start) * along_index / along_count
        for lateral_index in range(lateral_count * 2 + 1):
            lateral = -half_width + 2.0 * half_width * lateral_index / (lateral_count * 2)
            x = pose_x + cos_yaw * along - sin_yaw * lateral
            y = pose_y + sin_yaw * along + cos_yaw * lateral
            cost, reason = costmap_cost_at(message, x, y)
            if reason:
                return {
                    'detected': True,
                    'distance_m': round(max(0.0, along - start), 3),
                    'reason': reason,
                }
            if cost >= threshold:
                return {
                    'detected': True,
                    'distance_m': round(max(0.0, along - start), 3),
                    'cost': cost,
                    'x': round(x, 3),
                    'y': round(y, 3),
                }
    return {'detected': False}


def forward_obstacle_in_scan(
        scan, base_from_laser, settings, ignored_point=None):
    """Find a finite scan return inside the configured travel rectangle."""
    half_width = float(settings['half_width_m'])
    start = float(settings['front_edge_m'])
    end = start + float(settings['lookahead_m'])
    angle_min = float(scan.angle_min)
    angle_increment = float(scan.angle_increment)
    range_min = float(scan.range_min)
    range_max = float(scan.range_max)
    matrix = base_from_laser
    for index, range_m in enumerate(scan.ranges):
        try:
            range_m = float(range_m)
        except (TypeError, ValueError, OverflowError):
            continue
        if not math.isfinite(range_m) or not range_min <= range_m <= range_max:
            continue
        angle = angle_min + index * angle_increment
        laser_x = range_m * math.cos(angle)
        laser_y = range_m * math.sin(angle)
        x = (matrix[0][0] * laser_x + matrix[0][1] * laser_y
             + matrix[0][3])
        y = (matrix[1][0] * laser_x + matrix[1][1] * laser_y
             + matrix[1][3])
        if start <= x <= end and abs(y) <= half_width:
            if ignored_point is not None and ignored_point(x, y):
                continue
            return {
                'detected': True,
                'distance_m': round(max(0.0, x - start), 3),
                'x': round(x, 3),
                'y': round(y, 3),
                'source': 'scan',
            }
    return {'detected': False, 'source': 'scan'}


def self_filter_regions(config):
    """Return validated base-frame self-filter rectangles."""
    configured = config.get('self_filter_boxes_m')
    if configured is None:
        single = config.get('self_filter_box_m')
        configured = None if single is None else [single]
    if configured is None:
        return None
    if not isinstance(configured, (list, tuple)) or not configured:
        raise ValueError(
            'self_filter_boxes_m must be a non-empty list of '
            '[xmin, xmax, ymin, ymax] boxes in base_frame'
        )
    regions = []
    for index, box in enumerate(configured):
        if len(box) != 4 or not all(math.isfinite(v) for v in box):
            raise ValueError(
                f'self_filter_boxes_m[{index}] must be '
                '[xmin, xmax, ymin, ymax] in base_frame'
            )
        if box[0] >= box[1] or box[2] >= box[3]:
            raise ValueError(
                f'self_filter_boxes_m[{index}] must satisfy '
                'xmin < xmax and ymin < ymax'
            )
        regions.append(tuple(box))
    return tuple(regions)


def filter_body_returns(scan, base_from_laser, boxes):
    """Invalidate endpoints inside robot-owned regions without changing sensor geometry."""
    import numpy as np

    ranges = np.asarray(scan.ranges)
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    indices = np.flatnonzero(valid)
    angles = scan.angle_min + indices * scan.angle_increment
    points = ranges[indices] * np.stack((np.cos(angles), np.sin(angles)))
    endpoints = base_from_laser[:2, :2] @ points + base_from_laser[:2, 3, None]
    x, y = endpoints
    regions = (boxes,) if len(boxes) == 4 else boxes
    inside = np.zeros(x.shape, dtype=bool)
    for xmin, xmax, ymin, ymax in regions:
        inside |= (xmin <= x) & (x <= xmax) & (ymin <= y) & (y <= ymax)
    if not inside.any():
        return scan, 0
    filtered = copy(scan)
    values = ranges.copy()
    values[indices[inside]] = np.nan  # invalid ray, not a clear ray through the body
    filtered.ranges = values.tolist()
    return filtered, int(inside.sum())


class SpatialStore:
    def __init__(self, path):
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.conn = sqlite3.connect(path, check_same_thread=False)
        self.conn.row_factory = sqlite3.Row
        with self.conn:
            self.conn.executescript("""
                CREATE TABLE IF NOT EXISTS maps (
                    name TEXT PRIMARY KEY, pcd_path TEXT NOT NULL,
                    created_at REAL NOT NULL);
                CREATE TABLE IF NOT EXISTS poi (
                    name TEXT NOT NULL, description TEXT DEFAULT '',
                    x REAL NOT NULL, y REAL NOT NULL, yaw REAL NOT NULL,
                    map_name TEXT NOT NULL, UNIQUE(name, map_name));
                CREATE TABLE IF NOT EXISTS map_start_poses (
                    map_name TEXT PRIMARY KEY,
                    x REAL NOT NULL, y REAL NOT NULL, yaw REAL NOT NULL);
                CREATE TABLE IF NOT EXISTS routes (
                    name TEXT NOT NULL,
                    map_name TEXT NOT NULL,
                    points_json TEXT NOT NULL,
                    created_at REAL NOT NULL,
                    updated_at REAL NOT NULL,
                    PRIMARY KEY(name, map_name));
            """)

    def close(self):
        with self.lock:
            self.conn.close()

    def maps(self):
        with self.lock:
            return [dict(r) for r in self.conn.execute("SELECT * FROM maps ORDER BY created_at DESC")]

    def tags(self, name):
        with self.lock:
            return [dict(r) for r in self.conn.execute(
                "SELECT name,description,x,y,yaw FROM poi WHERE map_name=? ORDER BY name", (name,))]

    def map_start_pose(self, name):
        with self.lock:
            row = self.conn.execute(
                "SELECT x,y,yaw FROM map_start_poses WHERE map_name=?", (name,)).fetchone()
            return dict(row) if row is not None else None

    @staticmethod
    def _route_row(row):
        if row is None:
            return None
        try:
            points = normalize_route_points(row["points_json"])
        except (TypeError, ValueError, json.JSONDecodeError) as exc:
            raise RuntimeError(f"Stored route {row['name']!r} is invalid") from exc
        return {
            "name": row["name"],
            "map_name": row["map_name"],
            "points": route_points_payload(points),
            "created_at": row["created_at"],
            "updated_at": row["updated_at"],
        }

    def routes(self, map_name):
        with self.lock:
            rows = self.conn.execute(
                "SELECT * FROM routes WHERE map_name=? ORDER BY name",
                (map_name,),
            ).fetchall()
            return [self._route_row(row) for row in rows]

    def route(self, name, map_name):
        with self.lock:
            row = self.conn.execute(
                "SELECT * FROM routes WHERE name=? AND map_name=?",
                (name, map_name),
            ).fetchone()
            return self._route_row(row)

    def save_route(self, name, map_name, points):
        name = safe_name(name)
        map_name = safe_name(map_name)
        payload = json.dumps(
            route_points_payload(points),
            ensure_ascii=False,
            separators=(",", ":"),
        )
        now = time.time()
        with self.lock, self.conn:
            row = self.conn.execute(
                "SELECT created_at FROM routes WHERE name=? AND map_name=?",
                (name, map_name),
            ).fetchone()
            if row is None:
                self.conn.execute(
                    "INSERT INTO routes "
                    "(name,map_name,points_json,created_at,updated_at) "
                    "VALUES(?,?,?,?,?)",
                    (name, map_name, payload, now, now),
                )
            else:
                self.conn.execute(
                    "UPDATE routes SET points_json=?,updated_at=? "
                    "WHERE name=? AND map_name=?",
                    (payload, now, name, map_name),
                )
            return self.route(name, map_name)

    def delete_route(self, name, map_name):
        with self.lock, self.conn:
            return self.conn.execute(
                "DELETE FROM routes WHERE name=? AND map_name=?",
                (safe_name(name), safe_name(map_name)),
            ).rowcount

    def save_map(self, name, path, start_pose=None):
        with self.lock, self.conn:
            self.conn.execute("INSERT OR REPLACE INTO maps (name,pcd_path,created_at) VALUES(?,?,?)", (name, str(path), time.time()))
            if start_pose is not None:
                self.conn.execute("INSERT OR REPLACE INTO map_start_poses (map_name,x,y,yaw) VALUES(?,?,?,?)",
                                  (name, start_pose['x'], start_pose['y'], start_pose['yaw']))

    def tag(self, name, map_name, pose, description):
        with self.lock, self.conn:
            self.conn.execute("INSERT OR REPLACE INTO poi (name,description,x,y,yaw,map_name) VALUES(?,?,?,?,?,?)",
                              (name, description, pose['x'], pose['y'], pose['yaw'], map_name))

    def untag(self, name, map_name):
        with self.lock, self.conn:
            return self.conn.execute("DELETE FROM poi WHERE name=? AND map_name=?", (name, map_name)).rowcount

    def delete(self, name):
        with self.lock, self.conn:
            self.conn.execute("DELETE FROM routes WHERE map_name=?", (name,))
            self.conn.execute("DELETE FROM poi WHERE map_name=?", (name,))
            self.conn.execute("DELETE FROM map_start_poses WHERE map_name=?", (name,))
            self.conn.execute("DELETE FROM maps WHERE name=?", (name,))


class ControlledSpatialPlugin:
    MAP_RESPONSE_WAIT_S = 5.0
    ASYNC_MAP_ACTIONS = frozenset({
        'start_mapping',
        'stop_mapping',
        'load_map',
        'unload_map',
    })

    ACTION_PARAMS = {
        'start': [], 'info': [], 'stop': [],
        'start_mapping': ['map_name'], 'stop_mapping': [],
        'list_maps': [], 'load_map': ['map_name'], 'unload_map': [], 'delete_map': ['map_name'],
        'tag_place': ['name', 'description'], 'untag_place': ['name'], 'list_tags': [],
        'navigate_to_tag': ['tag_name'], 'navigate_to_pose': ['x', 'y', 'yaw'],
        'check_straight_path': ['tag_name'],
        'save_route': ['route_name', 'points'],
        'save_route_simple': [
            'route_name', 'ordered_tags', 'is_corner', 'pass_through'],
        'list_routes': [],
        'delete_route': ['route_name'],
        'start_route': ['route_name', 'start_tag', 'target_tag'],
        'stop_nav': [], 'get_pose': [],
    }

    def __init__(self, config, namespace, executor):
        self.config = config
        self.namespace = namespace
        self.executor = executor
        self.static_map_mode = config.get('static_map_mode', False)
        if type(self.static_map_mode) is not bool:
            raise ValueError('static_map_mode must be a boolean')
        self.static_map_name = (
            safe_name(config.get('static_map_name', ''))
            if self.static_map_mode else None
        )
        if self.static_map_mode and not self.static_map_name:
            raise ValueError('static_map_name is required in static_map_mode')
        self.localization_manager_socket = Path(config.get(
            'localization_manager_socket',
            '/opt/phanthy-motus/data/localization_control/control.sock'))
        self.localization_state_file = Path(config.get(
            'localization_state_file',
            '/opt/phanthy-motus/data/localization_control/state.json'))
        if self.static_map_mode:
            try:
                state = json.loads(self.localization_state_file.read_text(encoding='utf-8'))
                state_map = state.get('map_name')
                if state.get('mode') == 'static' and state_map:
                    self.static_map_name = safe_name(state_map)
            except (OSError, ValueError, TypeError, json.JSONDecodeError):
                pass
        self.root = Path(config.get('native_slam_pcd_dir', '/opt/phanthy-motus/data/maps'))
        self.root.mkdir(parents=True, exist_ok=True)
        self.store = SpatialStore(config.get('native_slam_db_path', '/opt/phanthy-motus/data/controlled_spatial.db'))
        self.vendor_dir = Path(config.get('vendor_map_dir', '/home/unix_ai/map_dir'))
        self.lock = threading.RLock()
        self.operations = threading.Lock()
        self.node = None
        self.active_map = None
        self.mapping = False
        self.localized_after = float('inf')
        self.pose = None
        self.pose_received = 0.0
        self.pose_source = None
        self.pose_stamp_after = 0.0
        self.pose_stamp = 0.0
        self.localization_verified = False
        self.localization_target = None
        self.mapping_start_pose = None
        self.scan_received = 0.0
        self.scan_frames = 0
        self.scan_frame = None
        self.scan_message = None
        self.external_scan_received = 0.0
        self.input_scan_frame = None
        self.relayed_scans = 0
        self.filtered_returns = 0
        self.scan_filter_error = ''
        self.self_filter = self_filter_regions(config)
        self.grid = None
        self.grid_received = 0.0
        self.global_costmap = None
        self.global_costmap_received = 0.0
        self.global_costmap_raw = None
        self.global_costmap_raw_received = 0.0
        self.local_costmap = None
        self.local_costmap_received = 0.0
        self.local_costmap_raw = None
        self.local_costmap_raw_received = 0.0
        self.nav2_obstacle_settings = nav2_obstacle_settings(config)
        self.nav2_path_preflight_settings = nav2_path_preflight_settings(config)
        self.nav2_final_position_settings = nav2_final_position_settings(config)
        self.nav2_speed_limit_settings = nav2_speed_limit_settings(config)
        self.straight_settings = straight_nav_settings(self.config)
        self.straight_cmd_pub = None
        self.straight_cmd_topic = self.straight_settings["cmd_topic"]
        self.speed_limit_pub = None
        self.speed_limit_type = None
        self.last_speed_limit_percentage = None
        self.twist_type = None
        self.nav = None
        self.map_operation = None
        self.last_map_operation = None
        self.map_response_events = {}
        self.last_navigation = None
        self.last_error = ''
        self.estop_active = False
        self.estop_latched = False
        self.estop_detail = ''
        self.estop_last_change = 0.0
        self.stop_generation = 0
        self.base_device = None

    def get_tool(self):
        props = {'action': {'type': 'string', 'enum': list(self.ACTION_PARAMS)},
                 **{key: {'type': 'string'} for key in (
                     'map_name', 'name', 'tag_name', 'description',
                     'route_name', 'start_tag', 'target_tag',
                     'ordered_tags', 'is_corner', 'pass_through')},
                 **{key: {'type': 'number'} for key in ('x', 'y', 'yaw')},
                 'points': {
                     'type': 'array',
                     'minItems': 2,
                     'items': {
                         'type': 'object',
                         'properties': {
                             'tag_name': {'type': 'string'},
                             'is_corner': {'type': 'boolean'},
                             'pass_through': {'type': 'boolean'},
                         },
                         'required': ['tag_name'],
                         'additionalProperties': False,
                     },
                 }}
        props['ordered_tags']['description'] = (
            'Simplified route order, comma-separated: p0,p1,p2,p3')
        props['is_corner']['description'] = (
            'Tags requiring a turn/stop, comma-separated: p2,p3')
        props['pass_through']['description'] = (
            'Tags that must be traversed without a terminal stop, comma-separated')
        return {'name': 'controlled_spatial', 'type': 'actuator', 'multiInstance': False,
                'description': 'Panther controlled SLAM: map manually and tag places. Routes store ordered tag references with marked corners and execute the required straight segments in one action. Navigation yaw is in radians.',
                'inputSchema': {'type': 'object', 'properties': props, 'required': ['action'],
                    'additionalProperties': False, 'x-resource': 'base',
                    'x-completion': {'actions': [
                                         'navigate_to_tag', 'navigate_to_pose',
                                         'start_route',
                                         *sorted(self.ASYNC_MAP_ACTIONS)],
                                     'timeout': int(self.straight_settings['route_timeout_s']) + 15},
                    'x-hooks': {'on_interrupt_motion': {'action': 'stop_nav'},
                                'on_interrupt_all': {'action': 'stop_nav'}},
                    'x-action-params': {a: {'params': p} for a, p in self.ACTION_PARAMS.items()}}}

    def start(self):
        if self.node is None:
            try:
                self._start_ros()
            except Exception:
                self._stop_ros()
                raise
            if self.static_map_mode:
                with self.lock:
                    self.active_map = self.static_map_name
                    self.mapping = False
                    self.localization_verified = False
                    self.localization_target = None
                    self.mapping_start_pose = None
                    self.localized_after = time.monotonic()

    def _start_ros(self):
        from rclpy.node import Node
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.action import ActionClient
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
        from diagnostic_msgs.msg import DiagnosticArray
        from nav_msgs.msg import OccupancyGrid
        from sensor_msgs.msg import LaserScan
        from nav2_msgs.msg import Costmap
        from nav2_msgs.action import ComputePathToPose, FollowPath
        from nav2_msgs.srv import ClearEntireCostmap
        from tf2_ros import Buffer, TransformListener
        from std_srvs.srv import Trigger, SetBool
        from unix_msgs.srv import SaveMap, LoadMap, DeleteMap, GetMapList
        source = self.config.get('single_lidar_topic', '')
        if source == '/scan':
            raise ValueError('single_lidar_topic must differ from /scan')
        straight_settings = self.straight_settings
        node = self.node = Node('panther_controlled_spatial')

        def while_active(callback):
            @wraps(callback)
            def guarded(*args):
                # A callback queued by the previous node must not touch new
                # publishers or caches after a stop/start.
                with self.lock:
                    if self.node is node:
                        callback(*args)
            return guarded

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node, spin_thread=False)
        group = ReentrantCallbackGroup()
        self.services = {}
        self.types = {'save_map': SaveMap, 'load_map': LoadMap, 'delete_map': DeleteMap,
                      'get_map_list': GetMapList, 'reset': Trigger, 'set_localization_mode': SetBool}
        for name, service_type in self.types.items():
            self.services[name] = self.node.create_client(service_type, '/unix_slam/' + name,
                                                          callback_group=group)
        self.node.create_subscription(PoseWithCovarianceStamped, '/pose', while_active(self._pose), 10, callback_group=group)
        self.initial_pose_type = PoseWithCovarianceStamped
        self.initial_pose_pub = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.twist_type = Twist
        self.straight_cmd_pub = self.node.create_publisher(
            Twist, self.straight_cmd_topic, 10)
        from rclpy.qos import qos_profile_sensor_data
        self.node.create_subscription(LaserScan, '/scan', while_active(self._scan), qos_profile_sensor_data, callback_group=group)
        self.node.create_subscription(
            DiagnosticArray, '/hardware_states',
            while_active(self._hardware_states), 10, callback_group=group)
        self.scan_relay = None
        if source:
            # The shipped vendor merger waits forever for a second lidar on
            # single-lidar Panthers. Preserve the real sensor frame/timestamps;
            # SLAM and Nav2 already consume /scan and use TF for the extrinsic.
            self.scan_relay = self.node.create_publisher(LaserScan, '/scan', 10)
            self.node.create_subscription(LaserScan, source, while_active(self._single_scan),
                                          qos_profile_sensor_data, callback_group=group)

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(OccupancyGrid, '/map', while_active(self._grid), qos, callback_group=group)
        # The global costmap already includes robot_radius and inflation_radius.
        self.node.create_subscription(
            OccupancyGrid, '/global_costmap/costmap',
            while_active(self._global_costmap), qos, callback_group=group)
        self.node.create_subscription(
            Costmap, '/global_costmap/costmap_raw',
            while_active(self._global_costmap_raw), qos, callback_group=group)
        self.node.create_subscription(
            OccupancyGrid, '/local_costmap/costmap',
            while_active(self._local_costmap), qos, callback_group=group)
        self.node.create_subscription(
            Costmap, '/local_costmap/costmap_raw',
            while_active(self._local_costmap_raw), qos, callback_group=group)
        if self.nav2_speed_limit_settings['enabled']:
            from nav2_msgs.msg import SpeedLimit

            self.speed_limit_type = SpeedLimit
            self.speed_limit_pub = self.node.create_publisher(
                SpeedLimit, self.nav2_speed_limit_settings['topic'], 10)
        self.client = ActionClient(
            self.node,
            FollowPath,
            self.config.get('follow_path_action', '/follow_path'),
            callback_group=group,
        )
        self.path_client = ActionClient(
            self.node,
            ComputePathToPose,
            self.config.get(
                'compute_path_action', '/compute_path_to_pose'),
            callback_group=group,
        )
        self.clear_costmap_type = ClearEntireCostmap
        self.nav2_clear_clients = [
            self.node.create_client(
                ClearEntireCostmap,
                service_name,
                callback_group=group,
            )
            for service_name in (
                '/local_costmap/clear_entirely_local_costmap',
                '/global_costmap/clear_entirely_global_costmap',
            )
        ]
        self.node.create_timer(0.5, while_active(self._watchdog), callback_group=group)
        self.node.create_timer(0.2, while_active(self._nav2_obstacle_tick), callback_group=group)
        if self.nav2_speed_limit_settings['enabled']:
            self.node.create_timer(0.2, while_active(self._nav2_speed_limit_tick), callback_group=group)
        self.node.create_timer(0.1, while_active(self._tf_pose), callback_group=group)
        self.executor.add_node(self.node)

    def stop(self):
        with self.lock:
            if getattr(self, 'map_operation', None) is not None:
                return {
                    'state': 'busy',
                    'error': 'A map/localization operation is still in progress',
                }
        if not self.operations.acquire(blocking=False):
            result = self.stop_nav()
            return {**result, 'state': 'busy', 'error': 'Another spatial operation is in progress. Retry stop.'}
        try:
            return self._stop_owned()
        finally:
            self.operations.release()

    def _stop_owned(self):
        if self.mapping:
            return {'state': 'mapping', 'map_name': self.active_map,
                    'error': 'Save the active map with stop_mapping before stopping the card'}
        result = self.stop_nav()
        if result['state'] != 'idle':
            if not self._wait_until(lambda: self.nav is None, timeout=3):
                return {**result, 'error': result.get('error') or
                        'Waiting for navigation to finish canceling. Retry stop when navigation ends.'}
        self._stop_ros()
        return {'state': 'idle'}

    def _stop_ros(self):
        with self.lock:
            node, self.node = self.node, None
            if node is None:
                return
            self.pose = self.pose_source = self.grid = None
            self.global_costmap = self.global_costmap_raw = None
            self.local_costmap = self.local_costmap_raw = None
            self.pose_received = self.pose_stamp = self.grid_received = 0.0
            self.global_costmap_received = self.global_costmap_raw_received = 0.0
            self.local_costmap_received = 0.0
            self.local_costmap_raw_received = 0.0
            self.speed_limit_pub = None
            self.speed_limit_type = None
            self.last_speed_limit_percentage = None
            self.scan_received = self.external_scan_received = 0.0
            self.scan_frame = self.input_scan_frame = None
            self.scan_message = None
            self.scan_filter_error = ''
            self.estop_active = False
            self.estop_latched = False
            self.estop_detail = ''
            self.estop_last_change = 0.0
            self.localization_verified = False
            # Keep active_map to protect the map still loaded by vendor SLAM
            # from deletion. The operator can load it again or unload it.
        self.executor.remove_node(node)
        try:
            if getattr(self, 'client', None) is not None:
                self.client.destroy()
            if getattr(self, 'path_client', None) is not None:
                self.path_client.destroy()
            for client in getattr(self, 'nav2_clear_clients', ()):
                client.destroy()
        finally:
            node.destroy_node()
            self.client = self.path_client = None
            self.nav2_clear_clients = []
            self.clear_costmap_type = None
            self.scan_relay = self.initial_pose_pub = None
            self.straight_cmd_pub = self.twist_type = None
            self.straight_cmd_topic = self.straight_settings["cmd_topic"]
            self.tf_listener = self.tf_buffer = None
            self.services = {}
        # The map display and later starts still share the persistent store.

    def _replace_straight_cmd_publisher(self, topic):
        """Create a publisher on a topic selected by the Panther base device."""
        if self.node is None or self.twist_type is None:
            raise RuntimeError('Straight command publisher is unavailable')
        previous = self.straight_cmd_pub
        publisher = self.node.create_publisher(self.twist_type, topic, 10)
        with self.lock:
            self.straight_cmd_pub = publisher
            self.straight_cmd_topic = topic
        if previous is not None and previous is not publisher:
            destroy = getattr(previous, 'destroy', None)
            if callable(destroy):
                try:
                    destroy()
                except Exception:
                    pass
        return publisher

    def _prepare_straight_cmd_topic(self):
        """Select and verify a real Panther base command topic before motion."""
        settings = getattr(self, 'straight_settings', None)
        if settings is None:
            settings = straight_nav_settings({})
        configured = str(settings['cmd_topic'])
        device = getattr(self, 'base_device', None)
        current_topic = getattr(self, 'straight_cmd_topic', configured)
        selected = current_topic
        if device is not None:
            selector = getattr(device, '_select_drive_topic', None)
            if not callable(selector):
                raise RuntimeError(
                    'Panther base device cannot verify a straight command topic')
            candidates = getattr(device, '_drive_candidates', None)
            allowed = None
            if callable(candidates):
                allowed = {str(topic) for topic in candidates()}
                if configured not in allowed:
                    raise RuntimeError(
                        f'straight_nav_cmd_topic {configured} is not '
                        f'in Panther base topics {sorted(allowed)}')
            selected, counts = selector()
            selected = str(selected)
            if allowed is not None and selected not in allowed:
                raise RuntimeError(
                    f'selected straight command topic {selected} is not '
                    f'in Panther base topics {sorted(allowed)}')
            if not isinstance(counts, dict) or counts.get(selected, 0) <= 0:
                raise RuntimeError(
                    f'no matched Panther base subscriber on {selected}')

        if self.straight_cmd_pub is None or current_topic != selected:
            self._replace_straight_cmd_publisher(selected)

        count_fn = getattr(self.straight_cmd_pub, 'get_subscription_count', None)
        if device is not None and callable(count_fn):
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                if count_fn() > 0:
                    return selected
                time.sleep(0.05)
            raise RuntimeError(
                f'straight command publisher did not match a subscriber on {selected}')
        return selected

    def _publish_straight_cmd(self, linear_x, angular_z):
        """Publish one straight-nav command without deciding whether it is safe."""
        publisher = self.straight_cmd_pub
        twist_type = self.twist_type
        if publisher is None or twist_type is None:
            return False
        values = (linear_x, angular_z)
        if any(isinstance(value, bool) or not isinstance(value, (int, float))
               or not math.isfinite(float(value)) for value in values):
            raise ValueError("straight-nav velocity values must be finite numbers")
        linear_x = float(linear_x)
        angular_z = float(angular_z)
        if linear_x < 0.0:
            raise ValueError("straight-nav reverse motion is disabled")
        if linear_x > self.straight_settings["linear_speed_mps"] + 1e-9:
            raise ValueError("straight-nav linear speed exceeds the configured limit")
        if abs(angular_z) > self.straight_settings["angular_speed_radps"] + 1e-9:
            raise ValueError("straight-nav angular speed exceeds the configured limit")
        message = twist_type()
        message.linear.x = linear_x
        message.angular.z = angular_z
        publisher.publish(message)
        return True

    def _stop_straight_cmd(self):
        """Publish an explicit zero without changing navigation state."""
        return self._publish_straight_cmd(0.0, 0.0)

    def _publish_escape_cmd(
            self, linear_x, linear_y, angular_z, allow_reverse=False):
        """Publish a bounded escape command with lateral motion enabled."""
        publisher = self.straight_cmd_pub
        twist_type = self.twist_type
        if publisher is None or twist_type is None:
            return False
        values = (linear_x, linear_y, angular_z)
        if any(isinstance(value, bool) or not isinstance(value, (int, float))
               or not math.isfinite(float(value)) for value in values):
            raise ValueError('escape command values must be finite numbers')
        linear_x = float(linear_x)
        linear_y = float(linear_y)
        angular_z = float(angular_z)
        if linear_x < 0.0 and not allow_reverse:
            raise ValueError('escape reverse motion is disabled')
        limit = self.nav2_obstacle_settings['escape_speed_mps']
        angular_limit = self.nav2_obstacle_settings['escape_angular_radps']
        if abs(linear_x) > limit + 1e-9 or abs(linear_y) > limit + 1e-9:
            raise ValueError('escape translation exceeds the configured limit')
        if abs(angular_z) > angular_limit + 1e-9:
            raise ValueError('escape rotation exceeds the configured limit')
        message = twist_type()
        message.linear.x = linear_x
        message.linear.y = linear_y
        message.angular.z = angular_z
        publisher.publish(message)
        return True

    def _stop_escape_cmd(self):
        return self._publish_escape_cmd(0.0, 0.0, 0.0)

    def _prepare_nav2_escape_control(self):
        """Pause vendor base control before publishing an escape twist."""
        device = getattr(self, 'base_device', None)
        if device is not None:
            device.base_check_available('controlled_spatial')
            if getattr(device, '_base_servo', None) is not None:
                device._base_servo.pause_for_explicit_command()
        self._prepare_straight_cmd_topic()

    def _publish_straight_stop_hold(self, duration_s=0.8):
        """Repeat zero long enough for the velocity smoother to consume it."""
        deadline = time.monotonic() + max(0.0, float(duration_s))
        while self.node is not None and time.monotonic() < deadline:
            self._stop_straight_cmd()
            time.sleep(0.05)

    def _start_straight_executor(self, target, plan, initial_probe=False):
        """Start the internal straight executor without exposing a new tool action."""
        if self.node is None:
            raise RuntimeError('Start controlled_spatial before straight navigation')
        self._prepare_straight_cmd_topic()
        if self.straight_cmd_pub is None or self.twist_type is None:
            raise RuntimeError('Straight command publisher is unavailable')
        with self.lock:
            if self.nav:
                raise RuntimeError('Navigation is already active')
            action_id = str(uuid.uuid4())
            navigator = StraightNavigator(
                self.straight_settings,
                timeout_s=self.config.get('navigation_timeout_s', 180),
            )
            cancel_event = threading.Event()
            nav = {
                'action_id': action_id,
                'target': dict(target),
                'state': 'starting',
                'mode': 'straight',
                'phase': 'turn_to_travel',
                'reason': '',
                'started': time.monotonic(),
                'cancel_event': cancel_event,
                'navigator': navigator,
                'plan': plan,
                'initial_probe': bool(initial_probe),
                'initial_probe_authorized': bool(initial_probe),
                'probe_executed': False,
            }
            thread = threading.Thread(
                target=self._run_straight_nav,
                args=(nav, plan),
                daemon=True,
                name='panther-straight-nav',
            )
            nav['thread'] = thread
            self.nav = nav
            try:
                thread.start()
            except Exception:
                self.nav = None
                raise
        return {
            'status': 'accepted',
            'action_id': action_id,
            'target': dict(target),
            'mode': 'straight',
        }

    def _start_route_executor(self, route_name, route, target_indices,
                              direction, start_tag, target_tag, tags_by_name):
        """Start one route action without creating one action per segment."""
        if self.node is None:
            raise RuntimeError('Start controlled_spatial before route navigation')
        self._prepare_straight_cmd_topic()
        if self.straight_cmd_pub is None or self.twist_type is None:
            raise RuntimeError('Straight command publisher is unavailable')
        route = normalize_route_points(route)
        target_indices = tuple(int(index) for index in target_indices)
        if not target_indices:
            raise ValueError('route target sequence is empty')
        final_index = target_indices[-1]
        target_names = [route[index].tag_name for index in target_indices]
        with self.lock:
            if self.nav:
                raise RuntimeError('Navigation is already active')
            action_id = str(uuid.uuid4())
            cancel_event = threading.Event()
            nav = {
                'action_id': action_id,
                'target': dict(target_tag),
                'state': 'starting',
                'mode': 'route',
                'phase': 'starting_route',
                'reason': '',
                'started': time.monotonic(),
                'cancel_event': cancel_event,
                'route_name': route_name,
                'route': route,
                'route_target_indices': target_indices,
                'route_target_names': target_names,
                'route_direction': direction,
                'route_final_index': final_index,
                'route_start_tag': start_tag,
                'route_target_tag': target_tag,
                'route_completed': [],
                'route_segment_index': 0,
                'route_tags': {name: dict(tag) for name, tag in tags_by_name.items()},
                'navigator': None,
                'plan': None,
            }
            thread = threading.Thread(
                target=self._run_straight_route,
                args=(nav,),
                daemon=True,
                name='panther-route-nav',
            )
            nav['thread'] = thread
            self.nav = nav
            try:
                thread.start()
            except Exception:
                self.nav = None
                raise
        return {
            'status': 'accepted',
            'action_id': action_id,
            'mode': 'route',
            'route_name': route_name,
            'start_tag': start_tag,
            'target_tag': target_tag,
            'route_targets': target_names,
        }

    def _run_straight_nav(self, nav, plan):
        """Run one turn-drive-turn navigation and publish its terminal result."""
        status, message = self._execute_straight_segment(
            nav, plan, initial_probe=nav.get('initial_probe', False))
        if self.nav is nav:
            self._finish(nav, status, message)

    def _execute_straight_segment(
            self, nav, plan, pass_through=False, initial_probe=False):
        """Run one straight segment without publishing an action completion."""
        navigator = nav['navigator']
        period = 1.0 / self.straight_settings['command_rate_hz']
        try:
            navigator.start(
                plan,
                pass_through=pass_through,
                start_blocked=initial_probe,
            )
            while True:
                with self.lock:
                    current = self.nav is nav
                    cancelled = nav['cancel_event'].is_set() or nav.get('state') == 'canceling'
                if not current:
                    return 'cancelled', 'Navigation was replaced or stopped'
                if self.node is None:
                    self.last_error = 'Straight navigation stopped because the ROS node is unavailable'
                    return 'error', self.last_error
                if cancelled:
                    navigator.cancel()
                    self._publish_straight_stop_hold()
                    return 'cancelled', 'Straight navigation cancelled'

                active_plan = navigator.plan
                phase = navigator.phase
                need_rotation = phase in (
                    'turn_to_travel', 'turn_to_final', 'probe_turn')
                need_segment = phase in (
                    'drive', 'wait_for_clear', 'probe_drive', 'probe_hold')
                segment_heading = (
                    navigator.probe_heading
                    if phase in ('probe_drive', 'probe_hold') else None)
                segment_max_length = None
                if phase == 'probe_drive':
                    segment_max_length = (
                        self.straight_settings['obstacle_probe_nudge_m']
                        + max(self.straight_settings['position_tolerance_m'], 0.20)
                    )
                elif phase == 'probe_hold':
                    segment_max_length = (
                        self.straight_settings['obstacle_probe_hold_m']
                        + max(self.straight_settings['position_tolerance_m'], 0.20)
                    )
                need_rejoin = phase == 'probe_hold'
                need_probe = (
                    phase == 'wait_for_clear'
                    and self.straight_settings['obstacle_probe_enabled']
                    and navigator.obstacle_probe_attempts
                    < self.straight_settings['obstacle_probe_attempt_limit']
                )
                safety = self._straight_safety_snapshot(
                    active_plan,
                    need_rotation=need_rotation,
                    need_segment=need_segment,
                    segment_heading=segment_heading,
                    segment_max_length=segment_max_length,
                    need_probe=need_probe,
                    need_rejoin=need_rejoin,
                )
                motion = navigator.tick(
                    safety['pose'],
                    pose_age_s=safety['pose_age_s'],
                    costmap_age_s=max(
                        safety['global_costmap_age_s'],
                        safety['local_costmap_age_s'],
                    ),
                    rotation_clear=safety['rotation_clear'],
                    segment_clear=safety['segment_clear'],
                    probe_left_clear=safety['probe_left_clear'],
                    probe_right_clear=safety['probe_right_clear'],
                    probe_left_clearance_m=safety['probe_left_clearance_m'],
                    probe_right_clearance_m=safety['probe_right_clearance_m'],
                    rejoin_clear=safety['rejoin_clear'],
                )
                with self.lock:
                    if self.nav is not nav:
                        self._stop_straight_cmd()
                        return 'cancelled', 'Navigation was replaced or stopped'
                    cancelled = (nav['cancel_event'].is_set()
                                 or nav.get('state') == 'canceling')
                    if cancelled:
                        motion = navigator.cancel()
                    else:
                        nav.update(
                            plan=navigator.plan,
                            state=motion.phase,
                            phase=motion.phase,
                            reason=motion.reason,
                            rotation_reason=safety['rotation_reason'],
                            segment_reason=safety['segment_reason'],
                            probe_left_reason=safety['probe_left_reason'],
                            probe_right_reason=safety['probe_right_reason'],
                            rejoin_reason=safety['rejoin_reason'],
                            probe_left_clearance_m=safety['probe_left_clearance_m'],
                            probe_right_clearance_m=safety['probe_right_clearance_m'],
                            obstacle_probe_attempts=navigator.obstacle_probe_attempts,
                            probe_executed=bool(navigator.obstacle_probe_attempts),
                            probe_side=navigator.probe_side,
                            cross_track_retries=navigator.cross_track_retries,
                        )
                    suppress_terminal_zero = (
                        pass_through
                        and motion.terminal
                        and motion.phase == 'completed'
                    )
                    if suppress_terminal_zero:
                        published = True
                    else:
                        published = self._publish_straight_cmd(
                            motion.linear_x, motion.angular_z)
                if not published:
                    raise RuntimeError('straight command publisher is unavailable')

                if cancelled:
                    self._publish_straight_stop_hold()
                    return 'cancelled', 'Straight navigation cancelled'
                if motion.terminal:
                    if not suppress_terminal_zero:
                        self._publish_straight_stop_hold()
                    status = {
                        'completed': 'completed',
                        'failed': 'error',
                        'cancelled': 'cancelled',
                    }.get(motion.phase, 'error')
                    return status, motion.reason
                time.sleep(period)
        except Exception as exc:
            stop_error = ''
            try:
                self._publish_straight_stop_hold()
            except Exception as stop_exc:
                stop_error = f'; stop output failed: {stop_exc}'
            self.last_error = f'Straight navigation failed: {exc}{stop_error}'
            return 'error', self.last_error

    def _run_straight_route(self, nav):
        """Run each required corner segment and finish the route once."""
        try:
            while True:
                with self.lock:
                    current = self.nav is nav
                    cancelled = (
                        nav['cancel_event'].is_set()
                        or nav.get('state') == 'canceling'
                    )
                    segment_index = int(nav['route_segment_index'])
                    target_indices = nav['route_target_indices']
                if not current:
                    return
                if cancelled:
                    self._publish_straight_stop_hold()
                    self._finish(nav, 'cancelled', 'Route navigation cancelled')
                    return
                if self.node is None:
                    self.last_error = (
                        'Route navigation stopped because the ROS node is unavailable')
                    self._finish(nav, 'error', self.last_error)
                    return
                if segment_index >= len(target_indices):
                    self._finish(
                        nav,
                        'completed',
                        f"Route {nav['route_name']} completed",
                    )
                    return

                route_target_index = target_indices[segment_index]
                next_target_index = (
                    target_indices[segment_index + 1]
                    if segment_index + 1 < len(target_indices)
                    else route_target_index
                )
                target = build_route_segment_target(
                    nav['route'],
                    nav['route_tags'],
                    route_target_index,
                    nav['route_final_index'],
                    nav['route_direction'],
                    next_target_index=next_target_index,
                )
                pose, pose_age = self._strict_pose_snapshot()
                if (pose is None
                        or pose_age > self.straight_settings['pose_timeout_s']):
                    with self.lock:
                        if self.nav is not nav:
                            return
                        nav.update(
                            state='wait_for_pose',
                            phase='wait_for_pose',
                            reason='route segment requires a fresh map-frame pose',
                        )
                    time.sleep(0.1)
                    continue

                plan = build_straight_plan(pose, target)
                navigator = StraightNavigator(
                    self.straight_settings,
                    timeout_s=self.config.get('navigation_timeout_s', 180),
                )
                with self.lock:
                    if self.nav is not nav:
                        return
                    nav.update(
                        navigator=navigator,
                        plan=plan,
                        route_current_tag=nav['route'][route_target_index].tag_name,
                        route_current_index=route_target_index,
                        state='starting_segment',
                        phase='starting_segment',
                        reason='starting the next straight route segment',
                    )

                route_point = nav['route'][route_target_index]
                pass_through = bool(
                    route_point.pass_through
                    and route_target_index != nav['route_final_index'])
                status, message = self._execute_straight_segment(
                    nav, plan, pass_through=pass_through)
                if status != 'completed':
                    self._finish(nav, status, message)
                    return

                with self.lock:
                    if self.nav is not nav:
                        return
                    nav['route_completed'].append(
                        nav['route'][route_target_index].tag_name)
                    nav['route_segment_index'] = segment_index + 1
                    nav.update(
                        state='between_segments',
                        phase='between_segments',
                        reason='route segment completed',
                    )
        except Exception as exc:
            stop_error = ''
            try:
                self._publish_straight_stop_hold()
            except Exception as stop_exc:
                stop_error = f'; stop output failed: {stop_exc}'
            self.last_error = f'Route navigation failed: {exc}{stop_error}'
            self._finish(nav, 'error', self.last_error)

    def _pose(self, msg):
        if msg.header.frame_id.lstrip('/') != 'map':
            return
        p = msg.pose.pose
        values = {'x': p.position.x, 'y': p.position.y, 'yaw': yaw_of(p.orientation)}
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        age = self.node.get_clock().now().nanoseconds / 1e9 - stamp
        if not all(math.isfinite(v) for v in values.values()) or age < -1 or age > 3:
            return
        with self.lock:
            if stamp <= self.pose_stamp_after:
                return
            if self._requires_localization():
                return  # use the same base_link TF for mapping, tags and localization
            self.pose = values
            self.pose_source = "/pose"
            self.pose_received = time.monotonic()
            self.pose_stamp = stamp

    def _tf_pose(self):
        from rclpy.time import Time
        try:
            transform = self.tf_buffer.lookup_transform('map', self.config.get('base_frame', 'base_link'), Time())
            stamp = transform.header.stamp.sec + transform.header.stamp.nanosec / 1e9
            age = self.node.get_clock().now().nanoseconds / 1e9 - stamp
            t = transform.transform.translation
            pose = {'x': t.x, 'y': t.y, 'yaw': yaw_of(transform.transform.rotation)}
            if age < -1 or age > 3 or not all(math.isfinite(v) for v in pose.values()):
                return
            with self.lock:
                source = 'tf:map->' + self.config.get('base_frame', 'base_link')
                if stamp <= self.pose_stamp_after or (self.pose_source == source and stamp <= self.pose_stamp):
                    return
                self.pose = pose
                self.pose_source = source
                self.pose_received = time.monotonic()
                self.pose_stamp = stamp
                if self.mapping and self.mapping_start_pose is None and self.grid is not None:
                    self.mapping_start_pose = dict(pose)
        except Exception:
            # TF is normally absent before SLAM starts or localization converges.
            return

    def _single_scan(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        age = self.node.get_clock().now().nanoseconds / 1e9 - stamp
        if age < -1 or age > 3 or not msg.ranges:
            return
        removed = 0
        if self.self_filter is not None:
            try:
                from rclpy.time import Time
                from spatial_inputs import transform_matrix

                transform = self.tf_buffer.lookup_transform(self.config.get('base_frame', 'base_link'),
                                                            msg.header.frame_id, Time.from_msg(msg.header.stamp))
                msg, removed = filter_body_returns(msg, transform_matrix(transform), self.self_filter)
            except Exception as exc:
                with self.lock:
                    self.scan_filter_error = str(exc)[:240]
                return
        with self.lock:
            self.input_scan_frame = msg.header.frame_id
            # Yield if the vendor merger starts producing real merged scans.
            if self.external_scan_received and time.monotonic() - self.external_scan_received < 3:
                return
            self.relayed_scans += 1
            self.filtered_returns += removed
            self.scan_filter_error = ''
        self.scan_relay.publish(msg)

    def _scan(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        age = self.node.get_clock().now().nanoseconds / 1e9 - stamp
        if age < -1 or age > 3 or not msg.ranges:
            return
        with self.lock:
            self.scan_received = time.monotonic()
            self.scan_frames += 1
            self.scan_frame = msg.header.frame_id
            self.scan_message = msg
            if self.input_scan_frame and msg.header.frame_id != self.input_scan_frame:
                self.external_scan_received = time.monotonic()

    def _hardware_states(self, msg):
        active, detail = estop_state_from_diagnostics(msg)
        with self.lock:
            previous = self.estop_active
            self.estop_active = active
            if detail:
                self.estop_detail = detail
            if active != previous:
                self.estop_last_change = time.monotonic()
            if active and not previous:
                self.estop_latched = True
                self.last_error = (
                    f'Emergency stop active ({detail}); navigation cancelled '
                    'and requires a new navigation command'
                )
        if active and not previous:
            threading.Thread(
                target=self._cancel_for_estop,
                name='panther-estop-cancel',
                daemon=True,
            ).start()

    def _cancel_for_estop(self):
        try:
            self.stop_nav()
        except Exception as exc:
            with self.lock:
                self.last_error = f'Emergency stop cancellation failed: {exc}'

    def _clear_estop_latch_for_navigation(self):
        lock = getattr(self, 'lock', None)
        with lock if lock is not None else nullcontext():
            if getattr(self, 'estop_active', False):
                raise RuntimeError(
                    f"Emergency stop is active "
                    f"({getattr(self, 'estop_detail', '')}); release it "
                    'before starting a new navigation')
            self.estop_latched = False
            if getattr(self, 'last_error', '').startswith('Emergency stop'):
                self.last_error = ''

    def _require_scan(self):
        if not self.scan_received or time.monotonic() - self.scan_received > 3:
            raise RuntimeError("No fresh /scan frames; check the configured single_lidar_topic or vendor /scan_sync/diagnostics")

    def _grid(self, msg):
        if msg.header.frame_id.lstrip('/') != 'map' or not msg.info.width or not msg.info.height:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        with self.lock:
            if stamp <= self.pose_stamp_after:
                return
            self.grid = msg
            self.grid_received = time.monotonic()

    def _global_costmap(self, msg):
        if msg.header.frame_id.lstrip('/') != 'map' or not msg.info.width or not msg.info.height:
            return
        with self.lock:
            self.global_costmap = msg
            self.global_costmap_received = time.monotonic()

    def _global_costmap_raw(self, msg):
        _, reason = _costmap_layout(msg)
        if reason or not msg.header.frame_id:
            return
        with self.lock:
            self.global_costmap_raw = msg
            self.global_costmap_raw_received = time.monotonic()

    def _local_costmap(self, msg):
        if not msg.header.frame_id or not msg.info.width or not msg.info.height:
            return
        with self.lock:
            self.local_costmap = msg
            self.local_costmap_received = time.monotonic()

    def _local_costmap_raw(self, msg):
        _, reason = _costmap_layout(msg)
        if reason or not msg.header.frame_id:
            return
        with self.lock:
            self.local_costmap_raw = msg
            self.local_costmap_raw_received = time.monotonic()

    def _costmap_age(self, message, received):
        if message is None or not received:
            return float("inf")
        receipt_age = max(0.0, time.monotonic() - received)
        stamp = getattr(getattr(message, "header", None), "stamp", None)
        if stamp is None or self.node is None:
            return float("inf")
        stamp_s = stamp.sec + stamp.nanosec / 1e9
        now_s = self.node.get_clock().now().nanoseconds / 1e9
        source_age = now_s - stamp_s
        if not math.isfinite(source_age) or source_age < -1.0:
            return float("inf")
        return max(receipt_age, max(0.0, source_age))

    def _straight_clear(self, start, target):
        """Check a center line against free global-costmap cells.

        The global costmap already inflates obstacles by robot_radius and
        inflation_radius. Unknown cells always block; known cells are checked
        against the configured maximum global cost.
        """
        with self.lock:
            msg = self.global_costmap
            received = self.global_costmap_received
        if (self._costmap_age(msg, received) > self.straight_settings['costmap_timeout_s']
                or msg.header.frame_id.lstrip('/') != 'map'):
            raise RuntimeError('No fresh global costmap for straight-line check')

        dx = float(target['x']) - float(start['x'])
        dy = float(target['y']) - float(start['y'])
        distance = math.hypot(dx, dy)
        steps = max(1, int(math.ceil(distance / 0.05)))
        cost_limit = self.straight_settings['max_global_cost']
        blocked = None
        for index in range(steps + 1):
            ratio = index / steps
            x = float(start['x']) + dx * ratio
            y = float(start['y']) + dy * ratio
            cost, reason = costmap_cost_at(msg, x, y)
            if reason:
                blocked = {'clear': False, 'reason': reason,
                           'x': x, 'y': y, 'cost': cost}
                break
            if cost < 0:
                blocked = {'clear': False, 'reason': 'unknown_space',
                           'x': x, 'y': y, 'cost': cost}
                break
            blocked_by_cost = cost >= cost_limit if cost_limit > 0 else cost != 0
            if blocked_by_cost:
                blocked = {'clear': False,
                           'reason': 'start_blocked' if index == 0 else 'blocked_or_unknown',
                           'x': x, 'y': y, 'cost': cost}
                break
        if blocked is None:
            return {'clear': True, 'distance_m': round(distance, 3),
                    'samples': steps + 1, 'source': 'global_costmap'}

        if (self.straight_settings.get('local_override_enabled', False)
                and blocked['reason'] in ('start_blocked', 'blocked_or_unknown')
                and distance <= self.straight_settings['obstacle_lookahead_m']):
            plan = build_straight_plan(start, target)
            local_clear, local_reason = self._live_segment_clear(plan)
            rotation_clear, rotation_reason = self._rotation_clear()
            if local_clear and rotation_clear:
                return {
                    'clear': True,
                    'distance_m': round(distance, 3),
                    'samples': steps + 1,
                    'source': 'local_costmap_override',
                    'global_block': blocked,
                    'local_reason': local_reason,
                    'rotation_reason': rotation_reason,
                }
            blocked['local_reason'] = local_reason
            blocked['rotation_reason'] = rotation_reason
        return blocked

    def _strict_pose_snapshot(self):
        with self.lock:
            pose = dict(self.pose) if self.pose is not None else None
            received = self.pose_received
        age = time.monotonic() - received if received else float("inf")
        return pose, age

    def _transform_pose_in_frame(self, frame_id):
        from rclpy.time import Time
        from spatial_inputs import transform_matrix

        transform = self.tf_buffer.lookup_transform(
            frame_id, self.config.get("base_frame", "base_link"), Time())
        matrix = transform_matrix(transform)
        return {
            "x": float(matrix[0, 3]),
            "y": float(matrix[1, 3]),
            "yaw": math.atan2(float(matrix[1, 0]), float(matrix[0, 0])),
        }

    def _transform_point(self, target_frame, source_frame, x, y):
        from rclpy.time import Time
        from spatial_inputs import transform_matrix

        transform = self.tf_buffer.lookup_transform(target_frame, source_frame, Time())
        matrix = transform_matrix(transform)
        return (
            float(matrix[0, 0] * x + matrix[0, 1] * y + matrix[0, 3]),
            float(matrix[1, 0] * x + matrix[1, 1] * y + matrix[1, 3]),
        )

    def _forward_obstacle_snapshot(self):
        settings = self.nav2_obstacle_settings
        if not settings['enabled']:
            return None
        with self.lock:
            scan = self.scan_message
            scan_received = self.scan_received
            grid = getattr(self, 'grid', None)
            current_pose = getattr(self, 'pose', None)
            pose_received = getattr(self, 'pose_received', 0.0)
        if scan is not None and time.monotonic() - scan_received <= 1.5:
            try:
                from rclpy.time import Time
                from spatial_inputs import transform_matrix

                transform = self.tf_buffer.lookup_transform(
                    self.config.get('base_frame', 'base_link'),
                    scan.header.frame_id,
                    Time.from_msg(scan.header.stamp),
                )
                ignored_point = None
                if (grid is not None and current_pose is not None
                        and time.monotonic() - pose_received
                        <= self.straight_settings['pose_timeout_s']):
                    layout, layout_error = _costmap_layout(grid)
                    if not layout_error:
                        pose = dict(current_pose)
                        cos_yaw = math.cos(pose['yaw'])
                        sin_yaw = math.sin(pose['yaw'])

                        def ignored_point(base_x, base_y):
                            map_x = (
                                pose['x'] + cos_yaw * base_x
                                - sin_yaw * base_y
                            )
                            map_y = (
                                pose['y'] + sin_yaw * base_x
                                + cos_yaw * base_y
                            )
                            cost, error = _costmap_cost_from_layout(
                                layout, map_x, map_y)
                            return not error and cost is not None and cost >= 50
                return forward_obstacle_in_scan(
                    scan,
                    transform_matrix(transform),
                    settings,
                    ignored_point=ignored_point,
                )
            except Exception:
                pass
        with self.lock:
            message = self.local_costmap_raw
            received = self.local_costmap_raw_received
        if (message is None
                or self._costmap_age(message, received) > 1.5):
            return None
        try:
            pose = self._transform_pose_in_frame(message.header.frame_id)
        except Exception:
            return None
        return forward_obstacle_in_costmap(message, pose, settings)

    def _rotation_clear(self):
        with self.lock:
            message = self.local_costmap
            received = self.local_costmap_received
        if self._costmap_age(message, received) > self.straight_settings["local_costmap_timeout_s"]:
            return False, "fresh local costmap is unavailable"
        try:
            pose = self._transform_pose_in_frame(message.header.frame_id)
        except Exception as exc:
            return False, f"base pose is unavailable in {message.header.frame_id}: {exc}"
        cost, reason = costmap_cost_at(message, pose["x"], pose["y"])
        if reason:
            return False, reason
        limit = self.straight_settings["max_local_cost"]
        clear = cost < limit if limit > 0 else cost == 0
        return clear, "rotation footprint is clear" if clear else "rotation footprint is blocked"

    def _nav2_collision_footprint(self):
        """Return the physical rectangular footprint used by Nav2 preflight."""
        obstacle_settings = self.nav2_obstacle_settings
        path_settings = self.nav2_path_preflight_settings
        margin = float(path_settings['clearance_margin_m'])
        return (
            float(obstacle_settings['footprint_half_length_m']) + margin,
            float(obstacle_settings['footprint_half_width_m']) + margin,
        )

    def _nav2_final_rotation_clear(self, target_yaw):
        """Check the final rotation in the local raw costmap footprint."""
        with self.lock:
            message = getattr(self, 'local_costmap_raw', None)
            received = getattr(self, 'local_costmap_raw_received', 0.0)
            map_pose = dict(self.pose) if self.pose is not None else None
        if message is None or map_pose is None:
            return False, 'raw local costmap or map pose is unavailable'
        if self._costmap_age(message, received) > 1.5:
            return False, 'fresh raw local costmap is unavailable'
        try:
            local_pose = self._transform_pose_in_frame(message.header.frame_id)
            target_map_x = map_pose['x'] + math.cos(float(target_yaw))
            target_map_y = map_pose['y'] + math.sin(float(target_yaw))
            target_local_x, target_local_y = self._transform_point(
                message.header.frame_id, 'map', target_map_x, target_map_y)
            target_local_yaw = math.atan2(
                target_local_y - local_pose['y'],
                target_local_x - local_pose['x'],
            )
            path_settings = self.nav2_path_preflight_settings
            half_length, half_width = self._nav2_collision_footprint()
            clear, blocked = rotation_sweep_clear(
                message,
                local_pose,
                target_local_yaw,
                half_length,
                half_width,
                float(path_settings['collision_cost_threshold']),
                float(path_settings['rotation_step_rad']),
                allow_unknown=True,
            )
        except Exception as exc:
            return False, f'final rotation footprint check failed: {exc}'
        if not clear:
            return (
                False,
                'final rotation footprint is blocked at '
                f'({blocked["x"]:.3f}, {blocked["y"]:.3f})',
            )
        return True, 'final rotation footprint is clear'

    def _live_segment_clearance(
            self, plan, *, heading_yaw=None, max_length_m=None):
        with self.lock:
            message = self.local_costmap
            received = self.local_costmap_received
            pose = dict(self.pose) if self.pose is not None else None
        if self._costmap_age(message, received) > self.straight_settings["local_costmap_timeout_s"]:
            return False, "fresh local costmap is unavailable", 0.0, None
        if pose is None:
            return False, "map-frame pose is unavailable", 0.0, None
        try:
            base = self._transform_pose_in_frame(message.header.frame_id)
            progress = straight_plan_progress(plan, pose)
            if heading_yaw is None:
                heading_yaw = plan.travel_yaw
                length = min(
                    progress["remaining_m"],
                    self.straight_settings["obstacle_lookahead_m"],
                )
            else:
                heading_yaw = normalize_angle(heading_yaw)
                length = min(
                    float(max_length_m or self.straight_settings["obstacle_lookahead_m"]),
                    self.straight_settings["obstacle_lookahead_m"],
                )
            if length <= self.straight_settings["position_tolerance_m"]:
                return True, "target is inside the arrival tolerance", length, None
            path_x = pose["x"] + math.cos(heading_yaw) * length
            path_y = pose["y"] + math.sin(heading_yaw) * length
            path_x, path_y = self._transform_point(
                message.header.frame_id, "map", path_x, path_y)
        except Exception as exc:
            return False, f"straight corridor transform failed: {exc}", 0.0, None
        dx = path_x - base["x"]
        dy = path_y - base["y"]
        distance = math.hypot(dx, dy)
        if distance <= 1e-6:
            return True, "straight corridor has no remaining length", 0.0, None
        ux, uy = dx / distance, dy / distance
        steps = max(1, int(math.ceil(distance / 0.05)))
        for index in range(steps + 1):
            along = distance * index / steps
            x = base["x"] + ux * along
            y = base["y"] + uy * along
            cost, reason = costmap_cost_at(message, x, y)
            if reason:
                return False, reason, along, cost
            limit = self.straight_settings["max_local_cost"]
            blocked = cost >= limit if limit > 0 else cost != 0
            if blocked:
                return (
                    False,
                    f"live corridor blocked at {along:.2f} m (cost={cost})",
                    along,
                    cost,
                )
        return True, f"live corridor clear for {distance:.2f} m", distance, None

    def _live_segment_clear(self, plan, *, heading_yaw=None, max_length_m=None):
        clear, reason, _, _ = self._live_segment_clearance(
            plan,
            heading_yaw=heading_yaw,
            max_length_m=max_length_m,
        )
        return clear, reason

    def _straight_safety_snapshot(
            self, plan, *, need_rotation, need_segment, segment_heading=None,
            segment_max_length=None, need_probe=False, need_rejoin=False):
        pose, pose_age = self._strict_pose_snapshot()
        with self.lock:
            global_message = self.global_costmap
            global_received = self.global_costmap_received
            local_message = self.local_costmap
            local_received = self.local_costmap_received
        global_age = self._costmap_age(global_message, global_received)
        local_age = self._costmap_age(local_message, local_received)
        if need_rotation:
            rotation_clear, rotation_reason = self._rotation_clear()
        else:
            rotation_clear, rotation_reason = True, "rotation check not required"
        if need_segment:
            segment_clear, segment_reason = self._live_segment_clear(
                plan,
                heading_yaw=segment_heading,
                max_length_m=segment_max_length,
            )
        else:
            segment_clear, segment_reason = True, "segment check not required"
        if need_rejoin:
            rejoin_clear, rejoin_reason = self._live_segment_clear(plan)
        else:
            rejoin_clear, rejoin_reason = True, "rejoin check not required"
        if need_probe and pose is not None:
            minimum_probe_length = (
                self.straight_settings["obstacle_probe_nudge_m"]
                + max(self.straight_settings["position_tolerance_m"], 0.20)
            )
            probe_scan_length = min(
                max(minimum_probe_length, 1.0),
                self.straight_settings["obstacle_lookahead_m"],
            )
            probe_base_yaw = pose["yaw"]
            _, raw_left_reason, probe_left_clearance_m, _ = self._live_segment_clearance(
                plan,
                heading_yaw=(
                    probe_base_yaw
                    + self.straight_settings["obstacle_probe_angle_rad"]
                ),
                max_length_m=probe_scan_length,
            )
            _, raw_right_reason, probe_right_clearance_m, _ = self._live_segment_clearance(
                plan,
                heading_yaw=(
                    probe_base_yaw
                    - self.straight_settings["obstacle_probe_angle_rad"]
                ),
                max_length_m=probe_scan_length,
            )
            probe_left_clear = probe_left_clearance_m >= minimum_probe_length
            probe_right_clear = probe_right_clearance_m >= minimum_probe_length
            probe_left_reason = (
                f"probe clearance {probe_left_clearance_m:.2f} m; "
                f"{raw_left_reason}"
            )
            probe_right_reason = (
                f"probe clearance {probe_right_clearance_m:.2f} m; "
                f"{raw_right_reason}"
            )
        else:
            probe_left_clear = False
            probe_right_clear = False
            probe_left_clearance_m = 0.0
            probe_right_clearance_m = 0.0
            reason = (
                "fresh map-frame pose is unavailable"
                if need_probe else "obstacle probe check not required"
            )
            probe_left_reason = reason
            probe_right_reason = reason
        return {
            "pose": pose,
            "pose_age_s": pose_age,
            "global_costmap_age_s": global_age,
            "local_costmap_age_s": local_age,
            "rotation_clear": rotation_clear,
            "rotation_reason": rotation_reason,
            "segment_clear": segment_clear,
            "segment_reason": segment_reason,
            "rejoin_clear": rejoin_clear,
            "rejoin_reason": rejoin_reason,
            "probe_left_clear": probe_left_clear,
            "probe_left_reason": probe_left_reason,
            "probe_left_clearance_m": probe_left_clearance_m,
            "probe_right_clear": probe_right_clear,
            "probe_right_reason": probe_right_reason,
            "probe_right_clearance_m": probe_right_clearance_m,
        }

    @staticmethod
    def _wait(future, timeout=10):
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout):
            # Service may still finish remotely. Do not imply it was rolled back.
            raise TimeoutError('ROS response timed out; remote operation outcome is unknown, check info before retrying')
        return future.result()

    def _call(self, name, **kwargs):
        client = self.services[name]
        if not client.wait_for_service(timeout_sec=2):
            raise RuntimeError(client.srv_name + ' is unavailable')
        request = self.types[name].Request(**kwargs)
        response = self._wait(client.call_async(request), self.config.get('service_timeout_s', 20))
        if hasattr(response, 'success') and not response.success:
            raise RuntimeError(response.message or name + ' failed')
        return response

    def _localization_mode(self, action, map_name=None):
        request = {'action': action}
        if map_name is not None:
            request['map_name'] = map_name
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
                client.settimeout(45)
                client.connect(str(self.localization_manager_socket))
                client.sendall(
                    (json.dumps(request, ensure_ascii=True) + '\n').encode('utf-8'))
                response = client.makefile('rb').readline()
        except OSError as exc:
            raise RuntimeError(
                'localization mode manager is unavailable: ' + str(exc)) from exc
        if not response:
            raise RuntimeError('localization mode manager returned no response')
        result = json.loads(response.decode('utf-8'))
        if not result.get('ok'):
            raise RuntimeError(result.get('error', 'localization mode switch failed'))
        return result

    def current_pose(self):
        with self.lock:
            if (self.pose is None or time.monotonic() - self.pose_received > 3
                    or self.pose_received <= self.localized_after):
                raise RuntimeError('No fresh map-frame pose after the last map transition; wait for localization')
            return dict(self.pose)

    def info(self):
        try:
            pose = self.current_pose()
        except RuntimeError:
            pose = None
        with self.lock:
            state = 'mapping' if self.mapping else 'idle'
            if self.node is not None and self.active_map and not self.mapping:
                ready = pose and (self.localization_verified or not self._requires_localization())
                state = 'localized' if ready else 'localizing'
            navigation = None
            if self.nav:
                navigation = {
                    key: value for key, value in self.nav.items()
                    if key not in (
                        'handle', 'future', 'thread', 'cancel_event',
                        'navigator', 'plan', 'path', 'route_tags',
                        'planning_thread', 'planning_cancel_event',
                        'pre_rotation_thread', 'pre_rotation_cancel_event',
                        'final_yaw_thread', 'final_yaw_cancel_event',
                    )
                }
                if navigation.get('route'):
                    navigation['route'] = route_points_payload(navigation['route'])
            map_operation = None
            active_map_operation = getattr(self, 'map_operation', None)
            if active_map_operation is not None:
                map_operation = {
                    key: value for key, value in active_map_operation.items()
                    if key != 'thread'
                }
            obstacle_settings = getattr(self, 'nav2_obstacle_settings', None)
            if obstacle_settings is None:
                obstacle_settings = nav2_obstacle_settings(self.config)
            speed_limit_settings = getattr(self, 'nav2_speed_limit_settings', None)
            if speed_limit_settings is None:
                speed_limit_settings = nav2_speed_limit_settings(self.config)
            final_position_settings = getattr(
                self, 'nav2_final_position_settings', None)
            if final_position_settings is None:
                final_position_settings = nav2_final_position_settings(
                    self.config)
            active_mode = navigation.get('mode') if navigation else None
            if active_mode == 'nav2':
                navigation_mode = 'nav2'
            elif active_mode in ('straight', 'route'):
                navigation_mode = 'straight'
            else:
                navigation_mode = (
                    'straight' if self.straight_settings['enabled']
                    else 'nav2'
                )
            return {'state': state,
                    'active_map': self.active_map, 'pose': pose, 'pose_source': self.pose_source,
                    'localization_verified': self.localization_verified,
                    'static_map_mode': getattr(self, 'static_map_mode', False),
                    'static_map_name': getattr(self, 'static_map_name', None),
                    'mapping_start_pose': self.mapping_start_pose,
                    'navigation': navigation,
                    'map_operation': map_operation,
                    'last_map_operation': getattr(
                        self, 'last_map_operation', None),
                    'last_navigation': self.last_navigation, 'error': self.last_error,
                    'estop': {
                        'active': getattr(self, 'estop_active', False),
                        'latched': getattr(self, 'estop_latched', False),
                        'detail': getattr(self, 'estop_detail', ''),
                        'last_change': getattr(self, 'estop_last_change', 0.0),
                    },
                    'scan': {'frames': self.scan_frames, 'frame_id': self.scan_frame,
                             'single_lidar_topic': self.config.get('single_lidar_topic'),
                             'relayed_frames': self.relayed_scans,
                             'filtered_body_returns': self.filtered_returns,
                             'filter_error': self.scan_filter_error,
                             'age_s': time.monotonic()-self.scan_received if self.scan_received else None},
                    'map_available': self.grid is not None,
                    'navigation_mode': navigation_mode,
                    'nav2_enabled': navigation_mode == 'nav2',
                    'nav2_obstacle_gate': {
                        'enabled': obstacle_settings['enabled'],
                        'front_edge_m': obstacle_settings['front_edge_m'],
                        'lookahead_m': obstacle_settings['lookahead_m'],
                        'half_width_m': obstacle_settings['half_width_m'],
                        'footprint_half_length_m': obstacle_settings[
                            'footprint_half_length_m'],
                        'footprint_half_width_m': obstacle_settings[
                            'footprint_half_width_m'],
                        'hold_s': obstacle_settings['hold_s'],
                        'max_attempts': obstacle_settings['max_attempts'],
                        'rotation_escape_shift_m': obstacle_settings[
                            'rotation_escape_shift_m'],
                        'rotation_escape_attempt_limit': obstacle_settings[
                            'rotation_escape_attempt_limit'],
                        'raw_costmap_available': getattr(self, 'local_costmap_raw', None) is not None,
                        'state': navigation.get('state') if navigation else None,
                        'attempts': navigation.get('obstacle_attempts') if navigation else 0,
                        'rotation_escape_attempts': (
                            navigation.get('rotation_escape_attempts')
                            if navigation else 0),
                        'rotation_escape_side': (
                            navigation.get('rotation_escape_side')
                            if navigation else None),
                        'rotation_escape_reason': (
                            navigation.get('rotation_escape_reason')
                            if navigation else ''),
                    },
                    'nav2_speed_limit': {
                        'enabled': speed_limit_settings['enabled'],
                        'cost_threshold': speed_limit_settings['cost_threshold'],
                        'speed_limit_mps': speed_limit_settings['speed_limit_mps'],
                        'percentage': speed_limit_settings['percentage'],
                        'publisher_ready': getattr(
                            self, 'speed_limit_pub', None) is not None,
                        'last_percentage': getattr(
                            self, 'last_speed_limit_percentage', None),
                    },
                    'nav2_final_position': {
                        'tolerance_m': final_position_settings['tolerance_m'],
                        'correction_limit': final_position_settings[
                            'correction_limit'],
                        'current_error_m': (
                            navigation.get('final_position_error_m')
                            if navigation else None),
                        'corrections': (
                            navigation.get('final_position_corrections', 0)
                            if navigation else 0),
                    },
                    'straight_nav': {
                        'enabled': self.straight_settings['enabled'],
                        'local_override_enabled': self.straight_settings['local_override_enabled'],
                        'cmd_topic': getattr(
                            self, 'straight_cmd_topic',
                            self.straight_settings['cmd_topic']),
                        'publisher_ready': self.straight_cmd_pub is not None,
                        'max_cross_track_m': self.straight_settings['max_cross_track_m'],
                        'approach_decel_mps2': self.straight_settings[
                            'approach_decel_mps2'],
                        'approach_min_speed_mps': self.straight_settings[
                            'approach_min_speed_mps'],
                        'cross_track_retry_limit': self.straight_settings['cross_track_retry_limit'],
                        'obstacle_probe_enabled': self.straight_settings['obstacle_probe_enabled'],
                        'obstacle_probe_attempt_limit': self.straight_settings[
                            'obstacle_probe_attempt_limit'],
                        'obstacle_probe_after_s': self.straight_settings['obstacle_probe_after_s'],
                        'obstacle_probe_angle_deg': math.degrees(
                            self.straight_settings['obstacle_probe_angle_rad']),
                        'obstacle_probe_nudge_m': self.straight_settings['obstacle_probe_nudge_m'],
                        'obstacle_probe_hold_m': self.straight_settings['obstacle_probe_hold_m'],
                        'obstacle_probe_search_max_m': self.straight_settings[
                            'obstacle_probe_search_max_m'],
                        'obstacle_probe_speed_mps': self.straight_settings['obstacle_probe_speed_mps'],
                        'obstacle_probe_max_heading_error_deg': math.degrees(
                            self.straight_settings['obstacle_probe_max_heading_error_rad']),
                        'obstacle_probe_max_cross_track_m': self.straight_settings[
                            'obstacle_probe_max_cross_track_m'],
                        'route_timeout_s': self.straight_settings['route_timeout_s'],
                        'route_start_tolerance_m': self.straight_settings['route_start_tolerance_m'],
                    },
                    'map_dir': str(self.root), 'vendor_map_dir': str(self.vendor_dir)}

    def _transition(self):
        with self.lock:
            if self.nav:
                raise RuntimeError('Stop navigation before changing maps')
            self.localized_after = time.monotonic()
            self.pose_stamp_after = self.node.get_clock().now().nanoseconds / 1e9 if self.node else 0.0
            self.pose = None
            self.localization_verified = False
            self.localization_target = None
            self.mapping_start_pose = None
            self.last_error = ''
            self.grid = None
            self.active_map = None

    def _restore_after_mapping_failure(self, previous_map):
        """Return the host to its pre-mapping localization mode."""
        rollback_error = ''
        if self.static_map_mode:
            try:
                if previous_map:
                    self._localization_mode('static', previous_map)
                    self.static_map_name = previous_map
                else:
                    self._localization_mode('idle')
            except Exception as exc:
                rollback_error = str(exc)
                try:
                    self._localization_mode('idle')
                except Exception:
                    pass
        with self.lock:
            self.mapping = False
            self.active_map = previous_map
            self.localization_verified = False
            self.localization_target = None
            self.mapping_start_pose = None
            self.pose = None
            self.pose_source = None
            self.pose_received = 0.0
            self.grid = None
            self.localized_after = time.monotonic()
        if rollback_error:
            self.last_error = (
                'Mapping start failed and host localization rollback also '
                f'failed: {rollback_error}')
        return rollback_error

    def _requires_localization(self):
        return self.config.get('require_origin_localization') or self.config.get('require_tag_localization')

    def _localize(self, target):
        if self.mapping or not self.active_map or self.grid is None:
            raise RuntimeError('Wait for the loaded map before setting its pose')
        self._require_scan()
        if not all(math.isfinite(target[key]) for key in ('x', 'y', 'yaw')):
            raise ValueError('Invalid localization seed pose')
        with self.lock:
            if self.nav:
                raise RuntimeError('Stop navigation before setting the pose')
            self.localization_target = {
                'x': float(target['x']),
                'y': float(target['y']),
                'yaw': normalize_angle(float(target['yaw'])),
            }
            self.last_error = ''
        subscriber_timeout = float(
            self.config.get('localization_ready_timeout_s', 30.0)
        )
        if not self._wait_until(
                lambda: self.initial_pose_pub.get_subscription_count() > 0,
                timeout=subscriber_timeout):
            raise RuntimeError('No localization subscriber on /initialpose')
        message = self.initial_pose_type()
        stamp = self.node.get_clock().now()
        message.header.frame_id = 'map'
        message.header.stamp = stamp.to_msg()
        message.pose.pose.position.x = target['x']
        message.pose.pose.position.y = target['y']
        message.pose.pose.orientation.z = math.sin(target['yaw'] / 2)
        message.pose.pose.orientation.w = math.cos(target['yaw'] / 2)
        message.pose.covariance[0] = message.pose.covariance[7] = 0.15 ** 2
        message.pose.covariance[35] = math.radians(15) ** 2
        stamp_s = stamp.nanoseconds / 1e9
        with self.lock:
            self.localization_verified = False
            self.pose = None
            self.pose_stamp_after = stamp_s
            self.localized_after = time.monotonic()
        self.initial_pose_pub.publish(message)

        # Check the live base-frame TF after the seed, allowing for SLAM's
        # scan-matching period. A cached /pose message cannot confirm the seed.
        deadline = time.monotonic() + float(
            self.config.get('localization_settle_timeout_s', 10.0)
        )
        stable_since = None
        last_stamp = stamp_s
        while time.monotonic() < deadline:
            with self.lock:
                pose = self.pose
                if (pose and self.pose_source == 'tf:map->' + self.config.get('base_frame', 'base_link')
                        and self.pose_stamp > stamp_s and time.monotonic() - self.pose_received < 0.5
                        and pose_matches_localization_seed(pose, target)):
                    now = time.monotonic()
                    stable_since = now if stable_since is None else stable_since
                    if self.pose_stamp > last_stamp and now - stable_since >= 1.0:
                        self.localization_verified = True
                        self.localization_target = None
                        self.last_error = ''
                        return dict(pose)
                    last_stamp = self.pose_stamp
                else:
                    stable_since = None
            time.sleep(0.05)
        raise RuntimeError('SLAM pose did not settle within 0.25 m and 20 degrees of the requested pose')

    @staticmethod
    def _wait_until(ready, timeout=8):
        deadline = time.monotonic() + timeout
        while not ready():
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.05)
        return True

    def _archive(self, name):
        """Mirror native artifacts into the same persistent map root as G1/Tianyi."""
        target = self.root / safe_name(name)
        target.mkdir(parents=True, exist_ok=True)
        files = [p for p in self.vendor_dir.glob(name + '*')
                 if p.name == name or p.name.startswith(name + '.')]
        if not files:
            raise RuntimeError('Vendor reported save success but no native map files found in ' + str(self.vendor_dir))
        for path in files:
            if path.is_dir():
                shutil.copytree(path, target / path.name, dirs_exist_ok=True)
            else:
                shutil.copy2(path, target / path.name)
        with self.lock:
            grid = self.grid
        if grid is not None:
            from spatial_map import save_grid
            save_grid(target / 'occupancy.npz', grid)
            self._ensure_map_server_artifacts(target, name)
        self.store.save_map(name, target, self.mapping_start_pose)
        return target

    @staticmethod
    def _normalize_map_free_threshold(yaml_path, maximum=0.196):
        """Prevent 205-valued unknown pixels from loading as free space."""
        yaml_path = Path(yaml_path)
        text = yaml_path.read_text(encoding='utf-8')
        pattern = re.compile(
            r'(?m)^([ \t]*free_thresh[ \t]*:[ \t]*)'
            r'([0-9]+(?:\.[0-9]+)?)([ \t]*(?:#.*)?)$'
        )
        match = pattern.search(text)
        if match is None:
            return False
        current = float(match.group(2))
        maximum = float(maximum)
        if current <= maximum:
            return False
        backup = Path(str(yaml_path) + '.before_unknown_fix')
        if not backup.exists():
            shutil.copy2(yaml_path, backup)
        replacement = (
            match.group(1)
            + f'{maximum:.3f}'
            + match.group(3)
        )
        text = text[:match.start()] + replacement + text[match.end():]
        temporary = Path(str(yaml_path) + '.tmp')
        temporary.write_text(text, encoding='utf-8')
        temporary.replace(yaml_path)
        print(
            f'[map] normalized free_thresh in {yaml_path}: '
            f'{current:.3f} -> {maximum:.3f}',
            flush=True,
        )
        return True

    def _ensure_map_server_artifacts(self, target, name):
        """Create map_server PGM/YAML files when the vendor omits them."""
        yaml_path = target / f'{name}.yaml'
        image_path = target / f'{name}.pgm'
        if yaml_path.is_file() and image_path.is_file():
            self._normalize_map_free_threshold(yaml_path)
            return

        with self.lock:
            grid = self.grid
        if grid is None:
            raise RuntimeError(
                'Cannot create map_server artifacts without an occupancy grid')
        width = int(grid.info.width)
        height = int(grid.info.height)
        resolution = float(grid.info.resolution)
        values = [int(value) for value in grid.data]
        if width <= 0 or height <= 0 or resolution <= 0:
            raise RuntimeError('Occupancy grid metadata is invalid')
        if len(values) != width * height:
            raise RuntimeError('Occupancy grid data does not match its dimensions')

        # map_server's PGM row 0 is the top of the image, while
        # OccupancyGrid row 0 is the bottom of the map.
        pixels = bytearray()
        for row in range(height - 1, -1, -1):
            start = row * width
            for value in values[start:start + width]:
                if value < 0:
                    pixels.append(205)
                elif value >= 50:
                    pixels.append(0)
                else:
                    pixels.append(254)

        image_tmp = Path(str(image_path) + '.tmp')
        image_tmp.write_bytes(
            f'P5\n{width} {height}\n255\n'.encode('ascii') + bytes(pixels))
        image_tmp.replace(image_path)

        origin = grid.info.origin
        q = origin.orientation
        yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y * q.y + q.z * q.z),
        )
        yaml_tmp = Path(str(yaml_path) + '.tmp')
        yaml_tmp.write_text(
            '\n'.join([
                f'image: {name}.pgm',
                f'resolution: {resolution:.12g}',
                'origin: [{:.12g}, {:.12g}, {:.12g}]'.format(
                    float(origin.position.x),
                    float(origin.position.y),
                    float(yaw),
                ),
                'negate: 0',
                'occupied_thresh: 0.65',
                'free_thresh: 0.196',
                '',
            ]),
            encoding='ascii',
        )
        yaml_tmp.replace(yaml_path)

    def _begin_map_operation(self, action, args):
        """Start a host localization/map transition without blocking MCP."""
        if action not in self.ASYNC_MAP_ACTIONS:
            raise ValueError(f'Unsupported asynchronous map action: {action}')
        args = dict(args or {})
        map_name = None
        if action in ('start_mapping', 'load_map'):
            map_name = safe_name(args.get('map_name', ''))
            args['map_name'] = map_name
        elif action == 'stop_mapping':
            map_name = self.active_map
        elif action == 'unload_map':
            map_name = self.active_map

        if action == 'start_mapping':
            self._require_scan()

        with self.lock:
            if getattr(self, 'map_operation', None) is not None:
                return {
                    'state': 'busy',
                    'error': 'Another map/localization operation is in progress',
                }
            if self.nav is not None:
                return {
                    'state': 'error',
                    'error': 'Stop navigation before changing maps or localization',
                }
            if action == 'start_mapping':
                if self.mapping:
                    raise RuntimeError(
                        'Mapping already active; save it before starting another map')
                if any(m['name'] == map_name for m in self.store.maps()):
                    raise ValueError('Map already exists; use a new map name')
            elif action == 'stop_mapping':
                if not self.mapping:
                    raise RuntimeError('Mapping is not active')
            elif action == 'load_map':
                if self.mapping:
                    raise RuntimeError(
                        'Save the active mapping session first')
                if self.static_map_mode and not (self.root / map_name).is_dir():
                    raise ValueError('Unknown map')
            elif action == 'unload_map' and self.mapping:
                raise RuntimeError('Stop mapping before unloading the map')

            action_id = str(uuid.uuid4())
            response_event = threading.Event()
            if not hasattr(self, 'map_response_events'):
                self.map_response_events = {}
            self.map_response_events[action_id] = response_event
            operation = {
                'action_id': action_id,
                'operation': action,
                'map_name': map_name,
                'state': 'starting',
                'started_at': time.time(),
                'thread': None,
            }
            self.map_operation = operation
            self.last_error = ''

        thread = threading.Thread(
            target=self._run_map_operation,
            args=(action, args, action_id),
            daemon=True,
            name=f'panther-{action}',
        )
        with self.lock:
            if getattr(self, 'map_operation', None) is not operation:
                return {
                    'state': 'error',
                    'error': 'Map operation was superseded before it started',
                }
            operation['thread'] = thread
            try:
                thread.start()
            except Exception:
                self.map_operation = None
                self.map_response_events.pop(action_id, None)
                raise
        return {
            'state': 'executing',
            'status': 'accepted',
            'action_id': MapActionId(action_id),
            'operation': action,
            'map_name': map_name,
        }

    def response_sent(self, action_id):
        if not isinstance(action_id, MapActionId):
            return
        with self.lock:
            event = getattr(self, 'map_response_events', {}).get(str(action_id))
        if event is not None:
            event.set()

    def _run_map_operation(self, action, args, action_id):
        with self.lock:
            operation = getattr(self, 'map_operation', None)
            if operation is None or operation.get('action_id') != action_id:
                return
            operation['state'] = 'running'
        try:
            result = self._dispatch(action, args, map_worker=True)
            expected_state = {
                'start_mapping': 'mapping',
                'stop_mapping': 'saved',
                'load_map': 'localized',
                'unload_map': 'idle',
            }[action]
            failed = (
                bool(result.get('error'))
                or result.get('state') != expected_state
            )
            status = 'error' if failed else 'completed'
            if failed:
                self.last_error = (
                    result.get('error')
                    or result.get('message')
                    or f'{action} ended in {result.get("state")}, '
                       f'expected {expected_state}'
                )
        except Exception as exc:
            self.last_error = str(exc)
            result = {'state': 'error', 'error': str(exc)}
            status = 'error'
        completion = {'operation': action, **result}
        with self.lock:
            if getattr(self, 'map_operation', None) is operation:
                self.map_operation = None
            self.last_map_operation = {
                'action_id': action_id,
                'operation': action,
                'status': status,
                'finished_at': time.time(),
                'result': result,
            }
            event = getattr(self, 'map_response_events', {}).get(action_id)
        if event is not None and not event.wait(self.MAP_RESPONSE_WAIT_S):
            print(
                f'[controlled_spatial] map response_sent not observed for '
                f'{action_id} after {self.MAP_RESPONSE_WAIT_S:g}s; '
                'posting completion anyway',
                flush=True,
            )
        with self.lock:
            getattr(self, 'map_response_events', {}).pop(action_id, None)
        threading.Thread(
            target=self._notify,
            args=(action_id, status, completion),
            daemon=True,
        ).start()

    def dispatch(self, action, args):
        try:
            if action == 'stop_nav':
                return self.stop_nav()
            if action == 'stop':
                return self.stop()
            if action == 'info':
                return self.info()
            if action == 'get_pose':
                with self.lock:
                    return {'pose': self.current_pose(), 'localization_verified': self.localization_verified}
            if not self.operations.acquire(blocking=False):
                return {'state': 'busy', 'error': 'Another mapping operation is in progress'}
            try:
                if action == 'start':
                    self.start()
                    return {'state': 'ready', 'data': self.info()}
                if self.node is None:
                    return {'state': 'error', 'error': 'Start controlled_spatial before using this action'}
                return self._dispatch(action, args)
            finally:
                self.operations.release()
        except Exception as exc:
            self.last_error = str(exc)
            return {'state': 'error', 'error': str(exc)}

    def _dispatch(self, action, args, map_worker=False):
        lock = getattr(self, 'lock', None)
        if lock is None:
            map_operation_active = getattr(
                self, 'map_operation', None) is not None
        else:
            with lock:
                map_operation_active = getattr(
                    self, 'map_operation', None) is not None
        if map_operation_active and not map_worker:
            return {
                'state': 'busy',
                'error': 'Another map/localization operation is in progress',
            }
        if action in self.ASYNC_MAP_ACTIONS and not map_worker:
            return self._begin_map_operation(action, args)
        if action == 'list_maps':
            if self.static_map_mode:
                directory_maps = sorted(
                    path.name for path in self.root.iterdir()
                    if path.is_dir() and (path / 'occupancy.npz').is_file()
                )
                return {'maps': self.store.maps(), 'vendor_maps': directory_maps}
            response = self._call('get_map_list')
            return {'maps': self.store.maps(), 'vendor_maps': list(response.map_names)}
        if action == 'start_mapping':
            if self.mapping:
                raise RuntimeError('Mapping already active; save it before starting another map')
            name = safe_name(args.get('map_name', ''))
            if any(m['name'] == name for m in self.store.maps()):
                raise ValueError('Map already exists; use a new map name')
            self._require_scan()
            with self.lock:
                previous_map = self.active_map or self.static_map_name
            host_mode_switch_attempted = False
            try:
                # The mapping SLAM process owns the vendor /unix_slam services.
                # They are not guaranteed to exist while static AMCL is active.
                if self.static_map_mode:
                    host_mode_switch_attempted = True
                    self._localization_mode('mapping')
                names = self._call('get_map_list').map_names
                if name in names or any(
                        m['name'] == name for m in self.store.maps()):
                    raise ValueError('Map already exists; use a new map name')
                self._transition()
                self._call('reset')
                self._call('set_localization_mode', data=False)
            except Exception as exc:
                rollback_error = ''
                if self.static_map_mode and host_mode_switch_attempted:
                    rollback_error = self._restore_after_mapping_failure(
                        previous_map)
                if rollback_error:
                    raise RuntimeError(
                        f'{exc}; host localization rollback also failed: '
                        f'{rollback_error}') from exc
                raise
            with self.lock:
                self.active_map = name
                self.mapping = True
                self.localization_verified = False
                self.localization_target = None
                self.localized_after = time.monotonic()
                self.last_error = ''
            if self._requires_localization() and not self._wait_until(lambda: self.mapping_start_pose is not None):
                return {'state': 'mapping', 'map_name': name,
                        'message': 'Keep the robot stationary until info shows mapping_start_pose; then move manually.'}
            return {'state': 'mapping', 'map_name': name, 'mapping_start_pose': self.mapping_start_pose,
                    'message': 'Move manually using the remote control; tag places then stop_mapping to save.'}
        if action == 'stop_mapping':
            if not self.mapping:
                raise RuntimeError('Mapping is not active')
            name = self.active_map
            mapping_pose = dict(self.current_pose())
            if self.grid is None:
                raise RuntimeError('No occupancy grid after the map transition; wait for the next SLAM map update')
            if self._requires_localization() and self.mapping_start_pose is None:
                raise RuntimeError('Wait for the mapping start pose before saving')
            self._call('save_map', map_name=name)
            target = self._archive(name)
            self._call('set_localization_mode', data=True)
            if self.static_map_mode:
                with self.lock:
                    self.grid = None
                    self.grid_received = 0.0
                    self.pose = None
                    self.pose_source = None
                    self.pose_received = 0.0
                    self.localization_verified = False
                    self.localization_target = None
                self._localization_mode('static', name)
                self.static_map_name = name
            with self.lock:
                self.mapping = False
                if not self.static_map_mode:
                    self.localization_verified = False
                    self.localization_target = None
                self.last_error = ''
            if self.static_map_mode:
                if not self._wait_until(lambda: self.grid is not None):
                    error = 'Static map did not become available after saving'
                    self.last_error = error
                    return {
                        'state': 'localizing',
                        'map_name': name,
                        'path': str(target),
                        'map_saved': True,
                        'error': error,
                    }
                try:
                    pose = self._localize(mapping_pose)
                except RuntimeError as exc:
                    self.last_error = str(exc)
                    return {
                        'state': 'localizing',
                        'map_name': name,
                        'path': str(target),
                        'map_saved': True,
                        'error': str(exc),
                        'message': (
                            'Map saved, but AMCL did not verify the mapping-end '
                            'pose; load_map at the saved start pose is required.'
                        ),
                    }
                return {
                    'state': 'saved',
                    'map_name': name,
                    'path': str(target),
                    'map_saved': True,
                    'pose': pose,
                    'localization_verified': True,
                    'seed_source': 'mapping_end_pose',
                }
            return {'state': 'saved', 'map_name': name,
                    'path': str(target), 'map_saved': True}
        if action == 'load_map':
            if self.mapping:
                raise RuntimeError('Save the active mapping session first')
            name = safe_name(args.get('map_name', ''))
            with self.lock:
                self.mapping_start_pose = None
                self.localization_target = None
                self.last_error = ''
            if self.static_map_mode:
                source = self.root / name
                if not source.is_dir():
                    raise ValueError('Unknown map')
                yaml_changed = False
                yaml_path = source / f'{name}.yaml'
                if yaml_path.is_file():
                    yaml_changed = self._normalize_map_free_threshold(
                        yaml_path)
                seed = self.store.map_start_pose(name)
                seed_source = (
                    'mapping_start_pose' if seed is not None
                    else 'static_map_amcl'
                )
                try:
                    p0 = next(
                        tag for tag in self.store.tags(name)
                        if tag['name'] == 'p0')
                except StopIteration:
                    p0 = None
                if p0 is not None:
                    seed = {
                        'x': p0['x'],
                        'y': p0['y'],
                        'yaw': p0['yaw'],
                    }
                    seed_source = 'p0_tag'
                with self.lock:
                    same_live_map = (
                        self.active_map == name
                        and self.localization_verified
                        and self.pose is not None
                        and time.monotonic() - self.pose_received <= 3
                        and not yaml_changed
                    )
                if not same_live_map:
                    self._localization_mode('static', name)
                    self.static_map_name = name
                    with self.lock:
                        self.active_map = name
                        self.localized_after = time.monotonic()
                        self.localization_verified = False
                        self.localization_target = None
                if not self._wait_until(lambda: self.grid is not None):
                    return {
                        'state': 'localizing',
                        'map_name': name,
                        'message': 'Waiting for the static-map AMCL transform',
                    }
                if seed is not None:
                    try:
                        pose = self._localize(seed)
                    except RuntimeError as exc:
                        self.last_error = str(exc)
                        return {
                            'state': 'localizing',
                            'map_name': name,
                            'seed_source': seed_source,
                            'error': str(exc),
                            'message': (
                                'AMCL is still settling at the saved seed; '
                                'wait for info.localization_verified=true.'
                            ),
                        }
                else:
                    try:
                        pose = self.current_pose()
                    except RuntimeError:
                        return {
                            'state': 'localizing',
                            'map_name': name,
                            'message': 'This map has no saved start pose; build and save a new map to use verified navigation.',
                        }
                return {
                    'state': 'localized' if seed is not None else 'localizing',
                    'map_name': name,
                    'pose': pose,
                    'seed_source': seed_source,
                }
            seed = self.store.map_start_pose(name)
            if name not in self._call('get_map_list').map_names:
                # Restore only this card's archived artifacts; never overwrite a native map.
                source = self.root / name
                if not source.is_dir():
                    raise ValueError('Unknown map')
                for path in source.iterdir():
                    if path.name != name and not path.name.startswith(name + '.'):
                        continue
                    dest = self.vendor_dir / path.name
                    if not dest.exists():
                        if path.is_dir():
                            shutil.copytree(path, dest)
                        else:
                            shutil.copy2(path, dest)
            self._transition()
            self._call('load_map', map_name=name)
            self._call('set_localization_mode', data=True)
            with self.lock:
                self.active_map = name
                self.localized_after = time.monotonic()
            result = {'state': 'localizing', 'map_name': name}
            if not self._requires_localization():
                return result
            if seed is None:
                return {**result, 'message': 'This map has no saved start pose. Build and save a new map to use verified navigation.'}
            result['seed_source'] = 'mapping_start_pose'
            try:
                if not self._wait_until(lambda: self.grid is not None):
                    raise RuntimeError('No fresh occupancy grid after loading the map')
                pose = self._localize(seed)
            except RuntimeError as exc:
                self.last_error = str(exc)
                return {
                    **result,
                    'state': 'localizing',
                    'error': str(exc),
                    'message': (
                        'AMCL is still settling at the mapping start pose; '
                        'wait for info.localization_verified=true.'
                    ),
                }
            return {**result, 'state': 'localized', 'pose': pose}
        if action == 'unload_map':
            if self.mapping:
                raise RuntimeError('Stop mapping before unloading the map')
            with self.lock:
                active = self.active_map
                has_nav = self.nav is not None
            if active is None:
                return {'state': 'idle', 'message': 'No map is loaded'}
            if has_nav:
                self.stop_nav()
            if self.static_map_mode:
                self._localization_mode('idle')
                with self.lock:
                    self.localized_after = time.monotonic()
                    self.pose_stamp_after = (
                        self.node.get_clock().now().nanoseconds / 1e9
                        if self.node else 0.0
                    )
                    self.pose = None
                    self.localization_verified = False
                    self.localization_target = None
                    self.mapping_start_pose = None
                    self.grid = None
                    self.active_map = None
                    self.last_error = ''
                return {'state': 'idle', 'map_name': active}
            # The vendor API has no separate unload call. Disabling localization
            # and resetting SLAM clears the chassis-side map while leaving the
            # archived map and its tags available for a later load_map.
            self._call('set_localization_mode', data=False)
            self._call('reset')
            with self.lock:
                self.localized_after = time.monotonic()
                self.pose_stamp_after = self.node.get_clock().now().nanoseconds / 1e9 if self.node else 0.0
                self.pose = None
                self.localization_verified = False
                self.localization_target = None
                self.mapping_start_pose = None
                self.grid = None
                self.active_map = None
                self.last_error = ''
            return {'state': 'idle', 'map_name': active}
        if action == 'delete_map':
            name = safe_name(args.get('map_name', ''))
            if name == self.active_map:
                raise ValueError('Cannot delete the active map; load another map first')
            if not any(m['name'] == name for m in self.store.maps()):
                raise ValueError('Only maps managed by this card can be deleted')
            if not self.static_map_mode:
                self._call('delete_map', map_name=name)
            self.store.delete(name)
            target = self.root / name
            if target.is_dir():
                shutil.rmtree(target)
            if self.static_map_mode:
                for path in self.vendor_dir.glob(name + '*'):
                    if path.name != name and not path.name.startswith(name + '.'):
                        continue
                    if path.is_dir():
                        shutil.rmtree(path)
                    else:
                        path.unlink()
            return {'state': 'deleted', 'map_name': name}
        if action in ('list_tags', 'tag_place', 'untag_place'):
            if not self.active_map:
                raise ValueError('Load a map or start mapping first')
            if action == 'tag_place':
                if self.mapping and self._requires_localization() and self.mapping_start_pose is None:
                    raise RuntimeError('Wait for the mapping start pose before saving tags')
                if not self.mapping and self._requires_localization() and not self.localization_verified:
                    raise RuntimeError('Confirm localization with load_map at the mapping start pose before saving tags')
                self.store.tag(safe_name(args.get('name', '')), self.active_map,
                               self.current_pose(), str(args.get('description', ''))[:1024])
            elif action == 'untag_place':
                if not self.store.untag(safe_name(args.get('name', '')), self.active_map):
                    raise ValueError('Unknown tag')
            return {'map_name': self.active_map, 'tags': self.store.tags(self.active_map)}
        if action in ('save_route', 'save_route_simple'):
            if self.mapping or not self.active_map:
                raise ValueError('Load a saved map before saving a route')
            route_name = safe_name(args.get('route_name', ''))
            if action == 'save_route_simple':
                points = simple_route_points(
                    args.get('ordered_tags'),
                    args.get('is_corner'),
                    args.get('pass_through'),
                )
            else:
                points = normalize_route_points(args.get('points'))
            tags_by_name = {
                tag['name']: tag for tag in self.store.tags(self.active_map)
            }
            missing = [
                point.tag_name for point in points
                if point.tag_name not in tags_by_name
            ]
            if missing:
                raise ValueError(
                    'Route references unknown tags: ' + ', '.join(missing))
            route = self.store.save_route(
                route_name, self.active_map, points)
            return {
                'state': 'saved',
                'map_name': self.active_map,
                'route': route,
            }
        if action == 'list_routes':
            if not self.active_map:
                raise ValueError('Load a map before listing routes')
            return {
                'map_name': self.active_map,
                'routes': self.store.routes(self.active_map),
            }
        if action == 'delete_route':
            if not self.active_map:
                raise ValueError('Load a map before deleting a route')
            route_name = safe_name(args.get('route_name', ''))
            if not self.store.delete_route(route_name, self.active_map):
                raise ValueError('Unknown route')
            return {
                'state': 'deleted',
                'map_name': self.active_map,
                'route_name': route_name,
            }
        if action == 'start_route':
            if self.mapping or not self.active_map:
                raise ValueError('Load a saved map before route navigation')
            if not self.straight_settings['enabled']:
                raise RuntimeError('Enable straight navigation before starting a route')
            with self.lock:
                if self.nav:
                    raise RuntimeError('Navigation is already active')
            route_name = safe_name(args.get('route_name', ''))
            route_record = self.store.route(route_name, self.active_map)
            if route_record is None:
                raise ValueError('Unknown route')
            route = normalize_route_points(route_record['points'])
            start_tag_name = safe_name(args.get('start_tag', ''))
            target_tag_name = safe_name(args.get('target_tag', ''))
            tags_by_name = {
                tag['name']: tag for tag in self.store.tags(self.active_map)
            }
            missing = [
                point.tag_name for point in route
                if point.tag_name not in tags_by_name
            ]
            if missing:
                raise RuntimeError(
                    'Route references missing tags: ' + ', '.join(missing))
            if start_tag_name not in tags_by_name:
                raise ValueError(f'Unknown start tag: {start_tag_name}')
            if target_tag_name not in tags_by_name:
                raise ValueError(f'Unknown target tag: {target_tag_name}')

            pose = self.current_pose()
            self._require_scan()
            if self._requires_localization() and not self.localization_verified:
                raise RuntimeError(
                    'Confirm localization with load_map before route navigation')
            start_tag = tags_by_name[start_tag_name]
            start_distance = math.hypot(
                pose['x'] - float(start_tag['x']),
                pose['y'] - float(start_tag['y']),
            )
            tolerance = self.straight_settings['route_start_tolerance_m']
            if start_distance > tolerance:
                raise RuntimeError(
                    f'Robot is {start_distance:.2f} m from start tag '
                    f'{start_tag_name}; move within {tolerance:.2f} m')

            self._clear_estop_latch_for_navigation()
            target_indices = plan_route_target_indices(
                route, start_tag_name, target_tag_name)
            direction = route_direction(
                route, start_tag_name, target_tag_name)
            result = self._start_route(
                route_name,
                route,
                target_indices,
                direction,
                start_tag_name,
                tags_by_name[target_tag_name],
                tags_by_name,
            )
            result.update(
                start_distance_m=round(start_distance, 3),
                straight_check={'enabled': True, 'mode': 'straight'},
            )
            return result
        if action == 'check_straight_path':
            if self.mapping or not self.active_map:
                raise ValueError('Load a saved map before checking a straight path')
            pose, pose_age = self._strict_pose_snapshot()
            if pose is None or pose_age > self.straight_settings['pose_timeout_s']:
                raise RuntimeError(
                    f"Straight-path check requires a map-frame pose newer than "
                    f"{self.straight_settings['pose_timeout_s']:.2f}s")
            self._require_scan()
            if self._requires_localization() and not self.localization_verified:
                raise RuntimeError('Confirm localization with load_map at the mapping start pose before checking a straight path')
            target = next((p for p in self.store.tags(self.active_map)
                           if p['name'] == args.get('tag_name')), None)
            if target is None:
                raise ValueError('Unknown tag; tag names must match exactly')
            check = self._straight_clear(pose, target)
            return {'state': 'clear' if check['clear'] else 'blocked',
                    'map_name': self.active_map,
                    'tag_name': target['name'],
                    'target': target,
                    'straight': check}
        if action in ('navigate_to_tag', 'navigate_to_pose'):
            if self.mapping or not self.active_map:
                raise ValueError('Load a saved map before navigation')
            self.current_pose()
            self._require_scan()
            if self._requires_localization() and not self.localization_verified:
                raise RuntimeError('Confirm localization with load_map at the mapping start pose before navigation')
            if action == 'navigate_to_tag':
                target = next((p for p in self.store.tags(self.active_map) if p['name'] == args.get('tag_name')), None)
                if target is None:
                    raise ValueError('Unknown tag; tag names must match exactly')
            else:
                target = {key: float(args[key]) for key in ('x', 'y', 'yaw')}
            if not all(math.isfinite(target[key]) for key in ('x', 'y', 'yaw')):
                raise ValueError('Pose values must be finite')
            self._clear_estop_latch_for_navigation()
            return self._navigate(
                target,
                force_nav2=action in ('navigate_to_tag', 'navigate_to_pose'),
            )
        raise ValueError('Unknown action: ' + action)

    def _navigate(self, target, nav2_fallback=False, force_nav2=False):
        device = self.base_device
        with device._base_gate if device is not None else nullcontext():
            if device is not None:
                if device._base_servo is not None:
                    device._base_servo.pause_for_explicit_command()
                device.base_check_available("controlled_spatial")
            return self._navigate_auto(
                target,
                nav2_fallback=nav2_fallback,
                force_nav2=force_nav2,
            )

    def _start_route(self, route_name, route, target_indices, direction,
                     start_tag, target_tag, tags_by_name):
        device = self.base_device
        with device._base_gate if device is not None else nullcontext():
            if device is not None:
                if device._base_servo is not None:
                    device._base_servo.pause_for_explicit_command()
                device.base_check_available("controlled_spatial")
            return self._start_route_executor(
                route_name,
                route,
                target_indices,
                direction,
                start_tag,
                target_tag,
                tags_by_name,
            )

    def _navigate_auto(self, target, nav2_fallback=False, force_nav2=False):
        """Run exactly one configured navigation mode."""
        with self.lock:
            if self.nav:
                raise RuntimeError('Navigation is already active')
        if force_nav2 or not self.straight_settings['enabled']:
            result = self._navigate_owned(target)
            result.update(
                mode='nav2',
                straight_check={
                    'enabled': False,
                    'fallback': False,
                    'forced': bool(force_nav2),
                },
            )
            return result

        start, start_age = self._strict_pose_snapshot()
        if start is None or start_age > self.straight_settings['pose_timeout_s']:
            raise RuntimeError(
                f"Straight navigation requires a map-frame pose newer than "
                f"{self.straight_settings['pose_timeout_s']:.2f}s")
        plan = build_straight_plan(start, target)
        check = self._straight_clear(start, target)
        allow_initial_probe = False
        start_blocked_probe = False
        reason = check.get('reason')
        probe_candidate = (
            reason == 'start_blocked'
            or (
                reason == 'blocked_or_unknown'
                and all(key in check for key in ('x', 'y'))
            )
        )
        if probe_candidate and self.straight_settings['obstacle_probe_enabled']:
            if reason == 'start_blocked':
                blocked_distance = 0.0
            else:
                try:
                    blocked_distance = math.hypot(
                        float(check['x']) - float(start['x']),
                        float(check['y']) - float(start['y']),
                    )
                except (TypeError, ValueError, OverflowError):
                    blocked_distance = float("inf")
            if blocked_distance <= self.straight_settings['obstacle_lookahead_m']:
                rotation_clear, rotation_reason = self._rotation_clear()
                allow_initial_probe = rotation_clear
                start_blocked_probe = bool(
                    rotation_clear and reason == 'start_blocked')
                check = dict(check)
                check['probe_start_rotation_clear'] = rotation_clear
                check['probe_start_rotation_reason'] = rotation_reason
        if check['clear'] or (allow_initial_probe and not nav2_fallback):
            if start_blocked_probe:
                result = self._start_straight_executor(
                    target, plan, initial_probe=True)
            else:
                result = self._start_straight_executor(target, plan)
            result.update(
                mode='straight',
                straight_check=check,
                recovery_pending=bool(allow_initial_probe),
                initial_probe_authorized=start_blocked_probe,
                plan={
                    'distance_m': round(plan.distance_m, 3),
                    'travel_yaw': plan.travel_yaw,
                },
            )
            return result

        if (
            nav2_fallback
            and check.get('reason') in ('start_blocked', 'blocked_or_unknown')
        ):
            result = self._navigate_owned(target)
            result.update(
                mode='nav2',
                straight_check={
                    **check,
                    'enabled': False,
                    'fallback': True,
                    'fallback_reason': check.get('reason'),
                },
            )
            return result

        raise RuntimeError(
            f"Straight-line path is blocked in straight mode: "
            f"{check.get('reason')}")

    def _navigate_owned(self, target):
        with self.lock:
            if self.nav:
                raise RuntimeError('Navigation is already active')
            generation = self.stop_generation
            current_pose = getattr(self, 'pose', None)
            pose = dict(current_pose) if current_pose is not None else None
        if pose is None:
            raise RuntimeError('A fresh map-frame pose is required for Nav2 navigation')
        if not self.client.wait_for_server(timeout_sec=2):
            raise RuntimeError('Nav2 follow_path action server is unavailable')
        path_settings = self.nav2_path_preflight_settings
        settings = self.nav2_obstacle_settings
        start_blocked = bool(
            path_settings['enabled']
            and settings['enabled']
            and self._lethal_start_cost() is not None
        )
        if not start_blocked and not self.path_client.wait_for_server(
                timeout_sec=2):
            raise RuntimeError(
                'Nav2 compute_path_to_pose action server is unavailable')
        action_id = str(uuid.uuid4())
        nav = {
            'action_id': action_id,
            'mode': 'nav2',
            'target': target,
            'final_yaw': normalize_angle(float(target['yaw'])),
            'path': None,
            'path_preflight': {
                'enabled': bool(path_settings['enabled']),
                'reason': 'start_blocked_escape' if start_blocked else '',
            },
            'state': 'starting',
            'started': time.monotonic(),
            'handle': None,
            'attempt': 0,
            'obstacle_gate_enabled': bool(settings['enabled']),
            'obstacle_attempts': 0,
            'obstacle_hold_active': False,
            'obstacle_hold_completed': False,
            'obstacle_hold_until': 0.0,
            'obstacle_cancel_done': False,
            'obstacle_clear_since': None,
            'obstacle_retry_after': None,
            'last_obstacle_detected': False,
            'planning_thread': None,
            'planning_cancel_event': None,
            'planning_retry': False,
            'planning_failures': 0,
            'pre_rotation_thread': None,
            'pre_rotation_cancel_event': None,
            'final_yaw_thread': None,
            'final_yaw_cancel_event': None,
            'final_position_error_m': None,
            'final_position_corrections': 0,
            'escape_heading': None,
            'escape_stage': None,
            'escape_side': None,
            'escape_path_heading': None,
            'escape_start_x': None,
            'escape_start_y': None,
            'escape_start_yaw': None,
            'escape_deadline': None,
            'escape_translation_x': None,
            'escape_translation_y': None,
            'escape_translation_yaw': None,
            'escape_translation_distance_m': 0.0,
            'escape_hazard_start': 0,
            'escape_reselections': 0,
            'rotation_escape_side': None,
            'rotation_escape_target_yaw': None,
            'rotation_escape_initial_yaw': None,
            'rotation_escape_start_x': None,
            'rotation_escape_start_y': None,
            'rotation_escape_limit_m': 0.0,
            'rotation_escape_deadline': None,
            'rotation_escape_clear_since': None,
            'rotation_escape_attempts': 0,
            'rotation_escape_reason': '',
        }
        with self.lock:
            if generation != self.stop_generation:
                raise RuntimeError('Navigation canceled before sending the goal')
            self.nav = nav
            try:
                if start_blocked:
                    self._begin_nav2_lethal_escape_locked(nav)
                else:
                    self._start_nav2_planning_locked(nav)
            except Exception:
                self.nav = None
                raise
        return {'status': 'accepted', 'action_id': action_id, 'target': target}

    def _start_nav2_planning_locked(self, nav):
        """Plan and validate one path without sending a motion goal yet."""
        with self.lock:
            if self.nav is not nav:
                return
            thread = nav.get('planning_thread')
            if thread is not None and thread.is_alive():
                return
            cancel_event = threading.Event()
            nav['state'] = 'planning'
            nav['handle'] = None
            nav['path'] = None
            nav['path_preflight'] = {
                'enabled': bool(self.nav2_path_preflight_settings['enabled']),
                'state': 'planning',
            }
            nav['planning_retry'] = False
            nav['obstacle_retry_after'] = None
            nav['planning_cancel_event'] = cancel_event
            thread = threading.Thread(
                target=self._run_nav2_planning,
                args=(nav, cancel_event),
                name='panther-nav2-plan',
                daemon=True,
            )
            nav['planning_thread'] = thread
        thread.start()

    def _run_nav2_planning(self, nav, cancel_event):
        try:
            pose, pose_age = self._strict_pose_snapshot()
            if pose is None or pose_age > self.straight_settings['pose_timeout_s']:
                raise RuntimeError(
                    'Nav2 path planning requires a fresh map-frame pose')
            if (self.nav2_path_preflight_settings['enabled']
                    and self.nav2_obstacle_settings['enabled']
                    and self._lethal_start_cost() is not None):
                with self.lock:
                    if (self.nav is not nav or cancel_event.is_set()
                            or nav.get('state') != 'planning'):
                        return
                    nav['planning_thread'] = None
                    nav['planning_cancel_event'] = None
                    self._begin_nav2_lethal_escape_locked(nav)
                return
            generation = self.stop_generation
            path, summary = self._compute_validated_nav2_path(
                nav['target'], pose, generation, cancel_event)
            with self.lock:
                if (self.nav is not nav or cancel_event.is_set()
                        or nav.get('state') != 'planning'):
                    return
                nav['path'] = path
                nav['path_preflight'] = summary
                nav['planning_thread'] = None
                nav['planning_cancel_event'] = None
                nav['planning_failures'] = 0
                first_yaw = summary.get('first_yaw')
                if first_yaw is None:
                    first_yaw = pose['yaw']
                    for first, second in zip(path.poses, path.poses[1:]):
                        dx = second.pose.position.x - first.pose.position.x
                        dy = second.pose.position.y - first.pose.position.y
                        if math.hypot(dx, dy) > 1e-6:
                            first_yaw = normalize_angle(math.atan2(dy, dx))
                            break
                first_yaw = normalize_angle(float(first_yaw))
                nav['pre_rotation_yaw'] = first_yaw
                yaw_error = normalize_angle(first_yaw - pose['yaw'])
                if abs(yaw_error) > self.straight_settings['yaw_tolerance_rad']:
                    nav['state'] = 'pre_rotating'
                    event = threading.Event()
                    nav['pre_rotation_cancel_event'] = event
                    thread = threading.Thread(
                        target=self._nav2_pre_rotation_loop,
                        args=(nav, event),
                        name='panther-nav2-pre-rotation',
                        daemon=True,
                    )
                    nav['pre_rotation_thread'] = thread
                    thread.start()
                else:
                    self._send_nav2_goal_locked(nav)
        except Exception as exc:
            settings = self.nav2_path_preflight_settings
            lethal_start_cost = None
            if self.nav2_obstacle_settings['enabled']:
                lethal_start_cost = self._lethal_start_cost()
            begin_escape = False
            with self.lock:
                if (self.nav is not nav or cancel_event.is_set()
                        or nav.get('state') != 'planning'):
                    return
                nav['planning_thread'] = None
                nav['planning_cancel_event'] = None
                nav['planning_failures'] = nav.get('planning_failures', 0) + 1
                nav['last_error'] = f'Nav2 path planning failed: {exc}'
                self.last_error = nav['last_error']
                if lethal_start_cost is not None:
                    begin_escape = True
                else:
                    nav['planning_retry'] = True
                    nav['state'] = 'waiting_retry'
                    nav['obstacle_retry_after'] = (
                        time.monotonic() + settings['retry_hold_s'])
            if begin_escape:
                self._begin_nav2_lethal_escape_locked(nav)

    def _request_nav2_path(self, target, pose):
        from nav2_msgs.action import ComputePathToPose

        settings = self.nav2_path_preflight_settings
        stamp = self.node.get_clock().now().to_msg()

        def fill(pose_stamped, x, y, yaw):
            pose_stamped.header.frame_id = 'map'
            pose_stamped.header.stamp = stamp
            pose_stamped.pose.position.x = float(x)
            pose_stamped.pose.position.y = float(y)
            pose_stamped.pose.orientation.z = math.sin(float(yaw) / 2)
            pose_stamped.pose.orientation.w = math.cos(float(yaw) / 2)

        goal = ComputePathToPose.Goal()
        # SmacPlanner2D plans in x/y. A neutral start yaw makes the caller's
        # intent explicit and keeps any future yaw-aware planner fallback from
        # inheriting the robot's current heading accidentally.
        fill(goal.start, pose['x'], pose['y'], 0.0)
        fill(goal.goal, target['x'], target['y'], target['yaw'])
        goal.planner_id = settings['planner_id']
        if hasattr(goal, 'use_start'):
            goal.use_start = True
        handle = self._wait(
            self.path_client.send_goal_async(goal),
            settings['request_timeout_s'],
        )
        if not handle.accepted:
            raise RuntimeError('Nav2 rejected the path planning request')
        response = self._wait(
            handle.get_result_async(),
            settings['request_timeout_s'],
        )
        if int(getattr(response, 'status', 0)) != 4:
            raise RuntimeError(
                'Nav2 path planner terminal status '
                + str(getattr(response, 'status', 'unknown')))
        payload = getattr(response, 'result', None)
        error_code = int(getattr(payload, 'error_code', 0) or 0)
        if error_code:
            raise RuntimeError(
                'Nav2 path planner error '
                f'{error_code}: {getattr(payload, "error_msg", "") or "unknown"}'
            )
        path = getattr(payload, 'path', None)
        if path is None:
            raise RuntimeError('Nav2 path planner returned no path')
        return path

    def _clear_nav2_costmaps(self):
        """Clear transient costmap data before a genuinely new replan."""
        request_type = getattr(self, 'clear_costmap_type', None)
        if request_type is None:
            return
        for client in getattr(self, 'nav2_clear_clients', ()):
            if not client.wait_for_service(timeout_sec=0.25):
                continue
            try:
                self._wait(client.call_async(request_type.Request()), 1.0)
            except Exception:
                continue

    def _compute_validated_nav2_path(
            self, target, pose, generation, cancel_event=None):
        settings = self.nav2_path_preflight_settings
        last_reason = 'no path planning attempt completed'
        if not settings['enabled']:
            path = orient_nav2_path(self._request_nav2_path(target, pose))
            return path, {
                'enabled': False,
                'planner_id': settings['planner_id'],
                'attempts': 1,
            }
        for attempt in range(1, settings['max_attempts'] + 1):
            if generation != self.stop_generation:
                raise RuntimeError('Navigation canceled during path preflight')
            if cancel_event is not None and cancel_event.is_set():
                raise RuntimeError('Navigation canceled during path preflight')
            try:
                path = orient_nav2_path(
                    self._request_nav2_path(target, pose))
                with self.lock:
                    costmap = getattr(self, 'global_costmap_raw', None)
                    received = getattr(
                        self, 'global_costmap_raw_received', 0.0)
                if costmap is None:
                    raise RuntimeError('raw global costmap is unavailable')
                costmap_age = self._costmap_age(costmap, received)
                if costmap_age > 1.5:
                    raise RuntimeError('raw global costmap is stale')
                half_length, half_width = self._nav2_collision_footprint()
                clear, reason, summary = validate_nav2_path(
                    path,
                    costmap,
                    pose,
                    normalize_angle(float(target['yaw'])),
                    half_length,
                    half_width,
                    float(settings['collision_cost_threshold']),
                    float(settings['sample_step_m']),
                    float(settings['rotation_step_rad']),
                )
                if clear:
                    summary.update(
                        enabled=True,
                        planner_id=settings['planner_id'],
                        attempts=attempt,
                        costmap_age_s=round(costmap_age, 3),
                    )
                    with self.lock:
                        if str(getattr(self, 'last_error', '')).startswith(
                                'Nav2 path preflight'):
                            self.last_error = ''
                    return path, summary
                last_reason = reason
            except Exception as exc:
                last_reason = str(exc)
            with self.lock:
                self.last_error = (
                    f'Nav2 path preflight attempt {attempt}/'
                    f'{settings["max_attempts"]} rejected: {last_reason}'
                )
            if attempt < settings['max_attempts']:
                self._clear_nav2_costmaps()
                if cancel_event is not None:
                    if cancel_event.wait(settings['retry_hold_s']):
                        raise RuntimeError(
                            'Navigation canceled during path preflight')
                else:
                    time.sleep(settings['retry_hold_s'])
        raise RuntimeError(
            'No footprint-safe Nav2 path after '
            f'{settings["max_attempts"]} plans: {last_reason}')

    def _make_nav2_goal(self, path):
        from nav2_msgs.action import FollowPath

        if path is None or not getattr(path, 'poses', None):
            raise RuntimeError('Validated FollowPath goal has no path')
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = str(
            self.config.get('follow_path_controller_id', '') or '')
        goal.goal_checker_id = str(
            self.config.get('follow_path_goal_checker_id', '') or '')
        if hasattr(goal, 'progress_checker_id'):
            goal.progress_checker_id = str(
                self.config.get('follow_path_progress_checker_id', '') or '')
        return goal

    def _send_nav2_goal_locked(self, nav):
        attempt = int(nav['attempt'])
        future = self.client.send_goal_async(
            self._make_nav2_goal(nav.get('path')))
        nav['future'] = future
        nav['handle'] = None
        nav['state'] = 'accepting'
        nav['started'] = time.monotonic()
        nav['obstacle_cancel_done'] = False
        nav['obstacle_hold_active'] = False
        nav['obstacle_hold_until'] = 0.0
        future.add_done_callback(
            lambda result: self._nav2_accepted(nav, result, attempt))

    def _nav2_accepted(self, nav, future, attempt):
        try:
            handle = future.result()
            with self.lock:
                current = self.nav is nav and nav['attempt'] == attempt
                if current:
                    nav['handle'] = handle
                    if handle.accepted and nav['state'] == 'accepting':
                        nav['state'] = 'navigating'
                cancel_now = (
                    current and nav['state'] in ('canceling', 'holding')
                ) or not current
            if not handle.accepted:
                if current and nav['state'] == 'holding':
                    with self.lock:
                        nav['obstacle_cancel_done'] = True
                elif current:
                    self._finish(nav, 'error', 'Nav2 rejected the goal')
                return
            if cancel_now:
                self._request_nav2_cancel(nav, handle)
            handle.get_result_async().add_done_callback(
                lambda result: self._nav2_result(nav, result, attempt))
        except Exception as exc:
            with self.lock:
                current = self.nav is nav and nav['attempt'] == attempt
                holding = current and nav['state'] == 'holding'
            if holding:
                with self.lock:
                    nav['obstacle_cancel_done'] = True
            elif current:
                self._finish(nav, 'error', str(exc))

    def _nav2_result(self, nav, future, attempt):
        try:
            result = future.result()
            status = {4: 'completed', 5: 'cancelled', 6: 'error'}.get(
                result.status, 'error')
            with self.lock:
                if self.nav is not nav or nav['attempt'] != attempt:
                    return
                if nav['state'] == 'holding':
                    nav['obstacle_cancel_done'] = True
                    nav['handle'] = None
                    return
                if (status == 'error'
                        and nav.get('obstacle_gate_enabled')
                        and self._lethal_start_cost() is not None):
                    self._begin_nav2_lethal_escape_locked(nav)
                    return
                if status == 'error' and nav.get('obstacle_gate_enabled'):
                    self._queue_nav2_retry_locked(nav)
                    return
                if status == 'completed' and nav.get('final_yaw') is not None:
                    self._begin_final_yaw_locked(nav)
                    return
            self._finish(nav, status, 'Nav2 terminal status ' + str(result.status))
        except Exception as exc:
            with self.lock:
                if self.nav is nav and nav['attempt'] == attempt:
                    self._finish(nav, 'error', str(exc))

    def _nav2_pre_rotation_loop(self, nav, cancel_event):
        """Rotate to the first path tangent before allowing linear motion."""
        blocked_since = None
        try:
            while not cancel_event.is_set():
                with self.lock:
                    if self.nav is not nav or nav.get('state') != 'pre_rotating':
                        return
                    target_yaw = float(nav['pre_rotation_yaw'])
                pose, pose_age = self._strict_pose_snapshot()
                if pose is None or pose_age > self.straight_settings['pose_timeout_s']:
                    self._finish(
                        nav, 'error',
                        'Nav2 startup rotation pose is unavailable',
                    )
                    return
                error = normalize_angle(target_yaw - pose['yaw'])
                tolerance = self.straight_settings['yaw_tolerance_rad']
                if abs(error) <= tolerance:
                    self._stop_straight_cmd()
                    with self.lock:
                        if self.nav is not nav or nav.get('state') != 'pre_rotating':
                            return
                        nav['pre_rotation_thread'] = None
                        nav['pre_rotation_cancel_event'] = None
                        self._send_nav2_goal_locked(nav)
                    return
                rotation_clear, rotation_reason = (
                    self._nav2_final_rotation_clear(target_yaw))
                if not rotation_clear:
                    self._stop_straight_cmd()
                    now = time.monotonic()
                    if blocked_since is None:
                        blocked_since = now
                    grace_s = max(
                        0.5,
                        self.nav2_path_preflight_settings['retry_hold_s'],
                    )
                    if now - blocked_since >= grace_s:
                        if self.nav2_obstacle_settings['enabled']:
                            self._begin_nav2_rotation_escape_locked(
                                nav,
                                target_yaw,
                                'Nav2 startup rotation blocked: '
                                + rotation_reason,
                            )
                            return
                        self._finish(
                            nav, 'error',
                            'Nav2 startup rotation blocked: '
                            + rotation_reason,
                        )
                        return
                    cancel_event.wait(0.1)
                    continue
                blocked_since = None
                angular = max(
                    -self.straight_settings['angular_speed_radps'],
                    min(
                        self.straight_settings['angular_speed_radps'],
                        error * 1.5,
                    ),
                )
                if abs(angular) < self.straight_settings['tracking_min_angular_speed_radps']:
                    angular = math.copysign(
                        self.straight_settings['tracking_min_angular_speed_radps'],
                        error,
                    )
                self._publish_straight_cmd(0.0, angular)
                cancel_event.wait(0.05)
        except Exception as exc:
            self._stop_straight_cmd()
            self._finish(nav, 'error', f'Nav2 startup rotation failed: {exc}')
        finally:
            if cancel_event.is_set():
                self._stop_straight_cmd()

    def _clear_nav2_rotation_escape_locked(self, nav, reason=''):
        """Clear startup-rotation escape state while holding the lock."""
        nav['pre_rotation_thread'] = None
        nav['pre_rotation_cancel_event'] = None
        nav['rotation_escape_side'] = None
        nav['rotation_escape_target_yaw'] = None
        nav['rotation_escape_initial_yaw'] = None
        nav['rotation_escape_start_x'] = None
        nav['rotation_escape_start_y'] = None
        nav['rotation_escape_limit_m'] = 0.0
        nav['rotation_escape_deadline'] = None
        nav['rotation_escape_clear_since'] = None
        nav['rotation_escape_reason'] = reason

    def _queue_nav2_rotation_escape_retry_locked(self, nav, reason):
        """Stop lateral escape and schedule a bounded rotation retry."""
        settings = self.nav2_obstacle_settings
        now = time.monotonic()
        with self.lock:
            if (self.nav is not nav
                    or nav.get('state') not in (
                        'pre_rotating', 'rotation_escaping')):
                return
        self._stop_escape_cmd()
        with self.lock:
            if self.nav is not nav:
                return
            self._clear_nav2_rotation_escape_locked(nav, reason)
            self.last_error = reason
            if (nav.get('rotation_escape_attempts', 0)
                    >= settings['rotation_escape_attempt_limit']):
                nav['state'] = 'blocked_waiting'
                nav['obstacle_retry_after'] = None
                nav['planning_retry'] = False
                return
            nav['state'] = 'waiting_retry'
            nav['obstacle_retry_after'] = now + settings['hold_s']
            nav['planning_retry'] = True

    def _begin_nav2_rotation_escape_locked(
            self, nav, target_yaw, reason):
        """Choose a safer lateral position before retrying rotation."""
        settings = self.nav2_obstacle_settings
        path_settings = self.nav2_path_preflight_settings
        with self.lock:
            if (self.nav is not nav
                    or nav.get('state') != 'pre_rotating'):
                return False
            nav['rotation_escape_attempts'] = (
                nav.get('rotation_escape_attempts', 0) + 1)
            attempt = nav['rotation_escape_attempts']
            local_message = getattr(self, 'local_costmap_raw', None)
            local_received = getattr(
                self, 'local_costmap_raw_received', 0.0)
            current_pose = getattr(self, 'pose', None)
            pose = dict(current_pose) if current_pose is not None else None
            pose_received = getattr(self, 'pose_received', 0.0)
        if attempt > settings['rotation_escape_attempt_limit']:
            self._queue_nav2_rotation_escape_retry_locked(
                nav,
                f'Rotation escape attempt limit reached: {reason}',
            )
            return False
        if (local_message is None or pose is None
                or self._costmap_age(local_message, local_received) > 1.5
                or time.monotonic() - pose_received
                > self.straight_settings['pose_timeout_s']):
            self._queue_nav2_rotation_escape_retry_locked(
                nav,
                f'Rotation escape has no fresh local costmap: {reason}',
            )
            return False
        try:
            local_pose = self._transform_pose_in_frame(
                local_message.header.frame_id)
            half_length, half_width = self._nav2_collision_footprint()
            candidate = lateral_rotation_escape_candidate(
                local_message,
                local_pose,
                half_length,
                half_width,
                float(path_settings['collision_cost_threshold']),
                float(settings['rotation_escape_shift_m']),
                float(path_settings['sample_step_m']),
            )
            if candidate is None:
                raise RuntimeError('both lateral directions are blocked')
            self._prepare_nav2_escape_control()
        except Exception as exc:
            self._queue_nav2_rotation_escape_retry_locked(
                nav,
                f'Rotation escape unavailable: {exc}',
            )
            return False
        now = time.monotonic()
        limit_m = min(
            float(candidate['clearance_m']),
            float(settings['rotation_escape_shift_m']),
        )
        with self.lock:
            if (self.nav is not nav
                    or nav.get('state') != 'pre_rotating'):
                return False
            nav['state'] = 'rotation_escaping'
            nav['pre_rotation_thread'] = None
            nav['pre_rotation_cancel_event'] = None
            nav['rotation_escape_side'] = candidate['side']
            nav['rotation_escape_target_yaw'] = normalize_angle(
                float(target_yaw))
            nav['rotation_escape_initial_yaw'] = float(pose['yaw'])
            nav['rotation_escape_start_x'] = float(pose['x'])
            nav['rotation_escape_start_y'] = float(pose['y'])
            nav['rotation_escape_limit_m'] = limit_m
            nav['rotation_escape_deadline'] = (
                now + limit_m / settings['escape_speed_mps'] + 2.0
            )
            nav['rotation_escape_clear_since'] = None
            nav['rotation_escape_reason'] = reason
            nav['obstacle_retry_after'] = None
            nav['planning_retry'] = False
            self.last_error = ''
        return True

    def _nav2_rotation_escape_tick(self, nav):
        """Translate sideways until an in-place rotation becomes safe."""
        settings = self.nav2_obstacle_settings
        path_settings = self.nav2_path_preflight_settings
        now = time.monotonic()
        with self.lock:
            if self.nav is not nav or nav.get('state') != 'rotation_escaping':
                return
            side = nav.get('rotation_escape_side')
            target_yaw = nav.get('rotation_escape_target_yaw')
            initial_yaw = nav.get('rotation_escape_initial_yaw')
            start_x = nav.get('rotation_escape_start_x')
            start_y = nav.get('rotation_escape_start_y')
            limit_m = float(nav.get('rotation_escape_limit_m', 0.0))
            deadline = float(
                nav.get('rotation_escape_deadline') or now)
            clear_since = nav.get('rotation_escape_clear_since')
            local_message = getattr(self, 'local_costmap_raw', None)
            local_received = getattr(
                self, 'local_costmap_raw_received', 0.0)
            current_pose = getattr(self, 'pose', None)
            pose = dict(current_pose) if current_pose is not None else None
            pose_received = getattr(self, 'pose_received', 0.0)
        if (side not in ('left', 'right') or target_yaw is None
                or initial_yaw is None or start_x is None
                or start_y is None or pose is None
                or local_message is None
                or self._costmap_age(local_message, local_received) > 1.5
                or time.monotonic() - pose_received
                > self.straight_settings['pose_timeout_s']):
            self._queue_nav2_rotation_escape_retry_locked(
                nav, 'Rotation escape lost pose or local costmap')
            return
        try:
            local_pose = self._transform_pose_in_frame(
                local_message.header.frame_id)
        except Exception as exc:
            self._queue_nav2_rotation_escape_retry_locked(
                nav, f'Rotation escape TF failed: {exc}')
            return
        direction = 1.0 if side == 'left' else -1.0
        unit_x = -math.sin(float(initial_yaw)) * direction
        unit_y = math.cos(float(initial_yaw)) * direction
        shifted_m = (
            (float(pose['x']) - float(start_x)) * unit_x
            + (float(pose['y']) - float(start_y)) * unit_y
        )
        if shifted_m < -0.03:
            self._queue_nav2_rotation_escape_retry_locked(
                nav,
                f'Rotation escape moved opposite the selected {side} side',
            )
            return
        if abs(normalize_angle(float(pose['yaw']) - float(initial_yaw))) > 0.12:
            self._queue_nav2_rotation_escape_retry_locked(
                nav, 'Rotation escape heading drifted beyond 0.12 rad')
            return
        half_length, half_width = self._nav2_collision_footprint()
        if not rectangular_footprint_clear(
                local_message,
                local_pose,
                half_length,
                half_width,
                float(path_settings['collision_cost_threshold'])):
            self._queue_nav2_rotation_escape_retry_locked(
                nav, 'Rotation escape footprint is no longer clear')
            return
        rotation_clear, rotation_reason = self._nav2_final_rotation_clear(
            float(target_yaw))
        if rotation_clear:
            if clear_since is None:
                clear_since = now
                with self.lock:
                    if self.nav is nav:
                        nav['rotation_escape_clear_since'] = now
            if now - clear_since >= 0.25:
                self._stop_escape_cmd()
                replan = False
                with self.lock:
                    if self.nav is not nav:
                        return
                    self._clear_nav2_rotation_escape_locked(
                        nav, rotation_reason)
                    self.last_error = ''
                    replan = True
                if replan:
                    self._start_nav2_planning_locked(nav)
                return
            self._stop_escape_cmd()
            return
        with self.lock:
            if self.nav is nav:
                nav['rotation_escape_clear_since'] = None
        if shifted_m >= max(0.0, limit_m - 0.01) or now >= deadline:
            self._queue_nav2_rotation_escape_retry_locked(
                nav,
                'Rotation escape exhausted its safe lateral travel',
            )
            return
        try:
            self._publish_escape_cmd(
                0.0,
                direction * settings['escape_speed_mps'],
                0.0,
            )
        except Exception as exc:
            self._queue_nav2_rotation_escape_retry_locked(
                nav, f'Rotation escape command failed: {exc}')

    def _begin_final_yaw_locked(self, nav):
        with self.lock:
            if self.nav is not nav or nav.get('state') != 'navigating':
                return
            nav['state'] = 'rotating_final'
            event = threading.Event()
            nav['final_yaw_cancel_event'] = event
            thread = threading.Thread(
                target=self._final_yaw_loop,
                args=(nav, event),
                name='panther-final-yaw',
                daemon=True,
            )
            nav['final_yaw_thread'] = thread
        thread.start()

    def _final_yaw_loop(self, nav, cancel_event):
        blocked_since = None
        settings = getattr(self, 'nav2_final_position_settings', None)
        if settings is None:
            settings = nav2_final_position_settings(
                getattr(self, 'config', {}))
        try:
            while not cancel_event.is_set():
                with self.lock:
                    if (self.nav is not nav
                            or nav.get('state') != 'rotating_final'):
                        return
                    target_yaw = float(nav['final_yaw'])
                    target = dict(nav.get('target') or {})
                pose, pose_age = self._strict_pose_snapshot()
                if pose is None or pose_age > self.straight_settings['pose_timeout_s']:
                    self._finish(
                        nav, 'error',
                        'Nav2 position reached but final-yaw pose is unavailable',
                    )
                    return
                try:
                    target_x = float(target['x'])
                    target_y = float(target['y'])
                except (KeyError, TypeError, ValueError):
                    self._finish(
                        nav, 'error',
                        'Final-position check has no valid target coordinates',
                    )
                    return
                position_error = math.hypot(
                    float(pose['x']) - target_x,
                    float(pose['y']) - target_y,
                )
                with self.lock:
                    if self.nav is nav:
                        nav['final_position_error_m'] = round(position_error, 3)
                if position_error > float(settings['tolerance_m']):
                    self._restart_nav2_for_final_position(
                        nav, cancel_event, position_error)
                    return
                error = normalize_angle(target_yaw - pose['yaw'])
                tolerance = self.straight_settings['yaw_tolerance_rad']
                if abs(error) <= tolerance:
                    self._stop_straight_cmd()
                    self._finish(
                        nav, 'completed',
                        'Nav2 position reached; final yaw aligned',
                    )
                    return
                rotation_clear, rotation_reason = (
                    self._nav2_final_rotation_clear(target_yaw))
                if not rotation_clear:
                    self._stop_straight_cmd()
                    now = time.monotonic()
                    if blocked_since is None:
                        blocked_since = now
                    grace_s = max(
                        0.5,
                        self.nav2_path_preflight_settings['retry_hold_s'],
                    )
                    if now - blocked_since >= grace_s:
                        self._finish(
                            nav, 'error',
                            f'Final yaw rotation blocked: {rotation_reason}',
                        )
                        return
                    cancel_event.wait(0.1)
                    continue
                blocked_since = None
                angular = max(
                    -self.straight_settings['angular_speed_radps'],
                    min(
                        self.straight_settings['angular_speed_radps'],
                        error * 1.5,
                    ),
                )
                if abs(angular) < self.straight_settings['tracking_min_angular_speed_radps']:
                    angular = math.copysign(
                        self.straight_settings['tracking_min_angular_speed_radps'],
                        error,
                    )
                self._publish_straight_cmd(0.0, angular)
                cancel_event.wait(0.05)
        except Exception as exc:
            self._stop_straight_cmd()
            self._finish(nav, 'error', f'Final yaw rotation failed: {exc}')
        finally:
            if cancel_event.is_set():
                self._stop_straight_cmd()

    def _restart_nav2_for_final_position(
            self, nav, cancel_event, position_error_m):
        """Replan when final rotation lost the required goal position."""
        self._stop_straight_cmd()
        settings = getattr(self, 'nav2_final_position_settings', None)
        if settings is None:
            settings = nav2_final_position_settings(
                getattr(self, 'config', {}))
        with self.lock:
            if (self.nav is not nav
                    or nav.get('state') != 'rotating_final'
                    or cancel_event.is_set()):
                return
            corrections = int(nav.get('final_position_corrections', 0))
            exhausted = corrections >= int(settings['correction_limit'])
            if not exhausted:
                nav['final_position_corrections'] = corrections + 1
                nav['final_position_error_m'] = round(
                    float(position_error_m), 3)
                nav['final_yaw_thread'] = None
                nav['final_yaw_cancel_event'] = None
                nav['attempt'] = int(nav.get('attempt', 0)) + 1
        if exhausted:
            self._finish(
                nav,
                'error',
                'Final position remained outside '
                f'{float(settings["tolerance_m"]):.3f} m after '
                f'{int(settings["correction_limit"])} corrections '
                f'({float(position_error_m):.3f} m)',
            )
            return
        self._start_nav2_planning_locked(nav)

    def _queue_nav2_retry_locked(self, nav):
        settings = self.nav2_obstacle_settings
        nav['handle'] = None
        nav['obstacle_hold_active'] = False
        nav['obstacle_cancel_done'] = True
        if nav['obstacle_attempts'] >= settings['max_attempts']:
            nav['state'] = 'blocked_waiting'
            nav['obstacle_retry_after'] = None
            return
        nav['obstacle_attempts'] += 1
        nav['state'] = 'waiting_retry'
        nav['obstacle_retry_after'] = time.monotonic() + settings['hold_s']
        nav['planning_retry'] = True

    def _start_cost_above(self, threshold):
        with self.lock:
            message = getattr(self, 'global_costmap', None)
            received = getattr(self, 'global_costmap_received', 0.0)
            raw_message = getattr(self, 'global_costmap_raw', None)
            raw_received = getattr(self, 'global_costmap_raw_received', 0.0)
            current_pose = getattr(self, 'pose', None)
            pose = dict(current_pose) if current_pose is not None else None
        if (raw_message is not None and pose is not None
                and raw_message.header.frame_id.lstrip('/') == 'map'
                and self._costmap_age(raw_message, raw_received) <= 1.5):
            threshold = float(threshold)
            radius = float(self.config.get('lethal_start_radius', 0.37))
            samples = [(pose['x'], pose['y'])]
            for index in range(24):
                angle = 2.0 * math.pi * index / 24.0
                samples.append((
                    pose['x'] + math.cos(angle) * radius,
                    pose['y'] + math.sin(angle) * radius,
                ))
            worst = 0
            for x, y in samples:
                cost, reason = costmap_cost_at(raw_message, x, y)
                if reason:
                    return threshold
                worst = max(worst, int(cost))
            return worst if worst >= threshold else None
        if (message is None or pose is None
                or message.header.frame_id.lstrip('/') != 'map'
                or self._costmap_age(message, received) > 1.5):
            return None
        cost, reason = costmap_cost_at(message, pose['x'], pose['y'])
        fallback_threshold = min(
            float(threshold),
            self.nav2_obstacle_settings['escape_cost_threshold'],
        )
        if reason or cost < fallback_threshold:
            return None
        return cost

    def _lethal_start_cost(self):
        settings = getattr(self, 'nav2_path_preflight_settings', None) or {}
        return self._start_cost_above(
            settings.get('collision_cost_threshold', 254))

    def _begin_nav2_lethal_escape_locked(self, nav):
        with self.lock:
            if self.nav is not nav:
                return True
            if nav.get('obstacle_attempts', 0) >= self.nav2_obstacle_settings['max_attempts']:
                nav['state'] = 'blocked_waiting'
                nav['obstacle_retry_after'] = None
                return True
            nav['obstacle_attempts'] = nav.get('obstacle_attempts', 0) + 1
        with self.lock:
            local_message = getattr(self, 'local_costmap_raw', None)
            local_received = getattr(self, 'local_costmap_raw_received', 0.0)
            global_message = getattr(self, 'global_costmap', None)
            global_received = getattr(self, 'global_costmap_received', 0.0)
            current_pose = getattr(self, 'pose', None)
            pose = dict(current_pose) if current_pose is not None else None
        if (local_message is None or global_message is None or pose is None
                or self._costmap_age(local_message, local_received) > 1.5
                or self._costmap_age(global_message, global_received) > 1.5
                or global_message.header.frame_id.lstrip('/') != 'map'):
            with self.lock:
                if self.nav is nav:
                    nav['state'] = 'blocked_waiting'
                    nav['obstacle_retry_after'] = None
            return True
        lateral = None
        candidate = None
        unsafe = None
        try:
            local_pose = self._transform_pose_in_frame(local_message.header.frame_id)
            target = nav.get('target') or {}
            target_dx = float(target.get('x', pose['x'])) - pose['x']
            target_dy = float(target.get('y', pose['y'])) - pose['y']
            preferred_heading = (
                math.atan2(target_dy, target_dx)
                if math.hypot(target_dx, target_dy) > 1e-6
                else pose['yaw']
            )
            path_settings = self.nav2_path_preflight_settings
            half_length, half_width = self._nav2_collision_footprint()
            current_clear = rectangular_footprint_clear(
                local_message,
                local_pose,
                half_length,
                half_width,
                float(path_settings['collision_cost_threshold']),
            )
            if current_clear:
                lateral = lateral_escape_candidate(
                    local_message, local_pose, self.nav2_obstacle_settings)
                if lateral is None:
                    candidate = lethal_escape_candidate(
                        local_message,
                        local_pose,
                        global_message,
                        pose,
                        self.nav2_obstacle_settings,
                        preferred_heading=preferred_heading,
                    )
            if lateral is None and candidate is None:
                unsafe = unsafe_translation_escape_candidate(
                    local_message,
                    local_pose,
                    half_length,
                    half_width,
                    float(path_settings['collision_cost_threshold']),
                    math.radians(
                        self.nav2_obstacle_settings['escape_scan_step_deg']),
                    float(self.nav2_obstacle_settings[
                        'rotation_escape_shift_m']),
                    float(path_settings['sample_step_m']),
                )
            if lateral is not None or candidate is not None or unsafe is not None:
                self._prepare_nav2_escape_control()
        except Exception as exc:
            candidate = None
            unsafe = None
            self.last_error = f'Lethal start escape unavailable: {exc}'
        with self.lock:
            if self.nav is not nav:
                return True
            if lateral is None and candidate is None and unsafe is None:
                nav['state'] = 'blocked_waiting'
                nav['obstacle_retry_after'] = None
                return True
            nav['state'] = 'escaping'
            nav['escape_path_heading'] = preferred_heading
            nav['escape_translation_x'] = None
            nav['escape_translation_y'] = None
            nav['escape_translation_yaw'] = None
            nav['escape_translation_distance_m'] = 0.0
            nav['escape_hazard_start'] = 0
            nav['escape_reselections'] = 0
            if lateral is not None:
                nav['escape_stage'] = 'lateral'
                nav['escape_side'] = lateral['side']
                nav['escape_heading'] = preferred_heading
            elif candidate is not None:
                nav['escape_stage'] = 'scan_rotate'
                nav['escape_side'] = None
                nav['escape_heading'] = candidate['heading']
            else:
                nav['escape_stage'] = 'unsafe_translate'
                nav['escape_side'] = None
                nav['escape_heading'] = normalize_angle(
                    pose['yaw'] + unsafe['relative_angle'])
                nav['escape_translation_x'] = unsafe['translation_x']
                nav['escape_translation_y'] = unsafe['translation_y']
                nav['escape_translation_yaw'] = normalize_angle(
                    pose['yaw'] + unsafe['relative_angle'])
                nav['escape_translation_distance_m'] = unsafe['distance_m']
                nav['escape_hazard_start'] = unsafe['start_hazard']
            nav['escape_start_x'] = pose['x']
            nav['escape_start_y'] = pose['y']
            nav['escape_start_yaw'] = pose['yaw']
            nav['escape_deadline'] = (
                time.monotonic()
                + self.nav2_obstacle_settings['escape_max_s']
            )
            if unsafe is not None:
                nav['escape_deadline'] = (
                    time.monotonic()
                    + unsafe['distance_m']
                    / self.nav2_obstacle_settings['escape_speed_mps']
                    + 2.0
                )
        return True

    def _stop_nav2_escape_wait(self, nav, reason):
        self._stop_escape_cmd()
        with self.lock:
            if self.nav is nav:
                nav['state'] = 'blocked_waiting'
                nav['obstacle_retry_after'] = None
                self.last_error = reason

    def _resume_nav2_after_escape(self, nav):
        self._stop_escape_cmd()
        with self.lock:
            if self.nav is not nav:
                return
            nav['attempt'] += 1
            nav['planning_retry'] = True
            self._start_nav2_planning_locked(nav)

    def _nav2_unsafe_translate_tick(
            self, nav, local_message, local_pose, global_message, pose):
        """Translate out of a footprint that is already unsafe."""
        settings = self.nav2_obstacle_settings
        path_settings = self.nav2_path_preflight_settings
        with self.lock:
            if self.nav is not nav or nav.get('state') != 'escaping':
                return
            start_x = nav.get('escape_start_x')
            start_y = nav.get('escape_start_y')
            start_yaw = nav.get('escape_start_yaw')
            translation_yaw = nav.get('escape_translation_yaw')
            command_x = nav.get('escape_translation_x')
            command_y = nav.get('escape_translation_y')
            target_distance = float(
                nav.get('escape_translation_distance_m', 0.0))
            start_hazard = int(nav.get('escape_hazard_start', 0))
        if (start_x is None or start_y is None or start_yaw is None
                or translation_yaw is None
                or command_x is None or command_y is None
                or target_distance <= 0.0):
            self._stop_nav2_escape_wait(
                nav, 'Unsafe-start escape has no translation target')
            return
        dx = float(pose['x']) - float(start_x)
        dy = float(pose['y']) - float(start_y)
        progress = (
            dx * math.cos(float(translation_yaw))
            + dy * math.sin(float(translation_yaw))
        )
        cross_track = abs(
            -dx * math.sin(float(translation_yaw))
            + dy * math.cos(float(translation_yaw))
        )
        if abs(normalize_angle(
                float(pose['yaw']) - float(start_yaw))) > 0.12:
            self._stop_nav2_escape_wait(
                nav, 'Unsafe-start escape heading drifted beyond 0.12 rad')
            return
        if progress < -0.02 or cross_track > 0.10:
            self._stop_nav2_escape_wait(
                nav, 'Unsafe-start escape left its translation corridor')
            return
        half_length, half_width = self._nav2_collision_footprint()
        hazard = rectangular_footprint_hazard(
            local_message, local_pose, half_length, half_width)
        if hazard > start_hazard:
            candidate = unsafe_translation_escape_candidate(
                local_message,
                local_pose,
                half_length,
                half_width,
                float(path_settings['collision_cost_threshold']),
                math.radians(settings['escape_scan_step_deg']),
                float(settings['rotation_escape_shift_m']),
                float(path_settings['sample_step_m']),
            )
            now = time.monotonic()
            with self.lock:
                if self.nav is not nav:
                    return
                reselect_count = int(nav.get('escape_reselections', 0))
                can_reselect = candidate is not None and reselect_count < 2
                if can_reselect:
                    nav['escape_reselections'] = reselect_count + 1
                    nav['escape_start_x'] = pose['x']
                    nav['escape_start_y'] = pose['y']
                    nav['escape_start_yaw'] = pose['yaw']
                    nav['escape_translation_x'] = candidate['translation_x']
                    nav['escape_translation_y'] = candidate['translation_y']
                    nav['escape_translation_yaw'] = normalize_angle(
                        pose['yaw'] + candidate['relative_angle'])
                    nav['escape_translation_distance_m'] = (
                        candidate['distance_m'])
                    nav['escape_hazard_start'] = candidate['start_hazard']
                    nav['escape_heading'] = normalize_angle(
                        pose['yaw'] + candidate['relative_angle'])
                    nav['escape_deadline'] = (
                        now + candidate['distance_m']
                        / settings['escape_speed_mps'] + 2.0
                    )
                    self.last_error = ''
            if can_reselect:
                self._stop_escape_cmd()
            else:
                self._stop_nav2_escape_wait(
                    nav,
                    'Unsafe-start escape increased footprint hazard and '
                    'found no replacement direction',
                )
            return
        if progress >= max(0.0, target_distance - 0.01):
            self._stop_escape_cmd()
            current_cost, reason = costmap_cost_at(
                global_message, pose['x'], pose['y'])
            threshold = float(
                path_settings['collision_cost_threshold'])
            if (reason is None and current_cost < threshold
                    and rectangular_footprint_clear(
                        local_message,
                        local_pose,
                        half_length,
                        half_width,
                        threshold)):
                self._resume_nav2_after_escape(nav)
            else:
                self._fallback_nav2_scan_escape(
                    nav, local_message, local_pose, global_message, pose)
            return
        try:
            speed = float(settings['escape_speed_mps'])
            self._publish_escape_cmd(
                float(command_x) * speed,
                float(command_y) * speed,
                0.0,
                allow_reverse=True,
            )
        except Exception as exc:
            self._stop_nav2_escape_wait(
                nav, f'Unsafe-start escape command failed: {exc}')

    def _nav2_lethal_escape_tick(self, nav):
        settings = self.nav2_obstacle_settings
        path_settings = getattr(self, 'nav2_path_preflight_settings', None)
        if path_settings is None:
            path_settings = nav2_path_preflight_settings({})
        now = time.monotonic()
        with self.lock:
            if self.nav is not nav or nav.get('state') != 'escaping':
                return
            deadline = nav.get('escape_deadline', now)
            heading = nav.get('escape_heading')
            stage = nav.get('escape_stage') or 'scan_rotate'
            side = nav.get('escape_side')
            path_heading = nav.get('escape_path_heading', heading)
        with self.lock:
            local_message = getattr(self, 'local_costmap_raw', None)
            local_received = getattr(self, 'local_costmap_raw_received', 0.0)
            global_message = getattr(self, 'global_costmap', None)
            global_received = getattr(self, 'global_costmap_received', 0.0)
            current_pose = getattr(self, 'pose', None)
            pose = dict(current_pose) if current_pose is not None else None
        if (local_message is None or global_message is None or pose is None
                or self._costmap_age(local_message, local_received) > 1.5
                or self._costmap_age(global_message, global_received) > 1.5):
            self._stop_nav2_escape_wait(nav, 'Lethal start escape lost map data')
            return
        current_cost, reason = costmap_cost_at(
            global_message, pose['x'], pose['y'])
        try:
            local_pose = self._transform_pose_in_frame(local_message.header.frame_id)
        except Exception as exc:
            self._stop_nav2_escape_wait(nav, f'Lethal start escape TF failed: {exc}')
            return
        half_length, half_width = self._nav2_collision_footprint()
        collision_threshold = float(
            path_settings['collision_cost_threshold'])
        footprint_clear = rectangular_footprint_clear(
            local_message,
            local_pose,
            half_length,
            half_width,
            collision_threshold,
        )
        if stage == 'unsafe_translate':
            if now >= deadline:
                self._stop_nav2_escape_wait(
                    nav, 'Unsafe-start translation escape timed out')
                return
            self._nav2_unsafe_translate_tick(
                nav, local_message, local_pose, global_message, pose)
            return
        if now >= deadline:
            if stage in ('lateral', 'rotate'):
                self._fallback_nav2_scan_escape(
                    nav, local_message, local_pose, global_message, pose)
            else:
                self._stop_nav2_escape_wait(nav, 'Lethal start escape timed out')
            return
        if stage == 'lateral':
            if footprint_clear:
                with self.lock:
                    if self.nav is nav:
                        nav['escape_stage'] = 'rotate'
                        nav['escape_heading'] = path_heading
                        nav['escape_deadline'] = now + settings['escape_max_s']
                stage = 'rotate'
                heading = path_heading
            else:
                side_heading = local_pose['yaw'] + (
                    math.pi / 2.0 if side == 'left' else -math.pi / 2.0
                )
                side_pose = dict(local_pose)
                side_pose['yaw'] = side_heading
                path_settings = {
                    'front_edge_m': 0.0,
                    'lookahead_m': settings['escape_shift_m'],
                    'half_width_m': settings['half_width_m'],
                    'cost_threshold': collision_threshold,
                }
                if forward_obstacle_in_costmap(
                        local_message, side_pose, path_settings)['detected']:
                    self._fallback_nav2_scan_escape(
                        nav, local_message, local_pose, global_message, pose)
                    return
                start_x = nav.get('escape_start_x')
                start_y = nav.get('escape_start_y')
                shifted = (
                    start_x is not None and start_y is not None
                    and math.hypot(pose['x'] - start_x, pose['y'] - start_y)
                    >= settings['escape_shift_m']
                )
                if shifted:
                    self._stop_escape_cmd()
                    with self.lock:
                        if self.nav is nav:
                            nav['escape_stage'] = 'rotate'
                            nav['escape_heading'] = path_heading
                            nav['escape_deadline'] = now + settings['escape_max_s']
                    return
                try:
                    lateral = (
                        settings['escape_speed_mps']
                        if side == 'left' else -settings['escape_speed_mps']
                    )
                    self._publish_escape_cmd(0.0, lateral, 0.0)
                except Exception as exc:
                    self._stop_nav2_escape_wait(
                        nav, f'Lethal start lateral escape failed: {exc}')
                return
        if heading is None or path_heading is None:
            self._stop_nav2_escape_wait(nav, 'Lethal start escape has no heading')
            return
        if not footprint_clear:
            self._stop_nav2_escape_wait(nav, 'Lethal start escape footprint is not clear')
            return
        yaw_error = normalize_angle(heading - pose['yaw'])
        if abs(yaw_error) > 0.08:
            try:
                angular = max(
                    -settings['escape_angular_radps'],
                    min(settings['escape_angular_radps'], yaw_error * 0.6),
                )
                self._publish_straight_cmd(0.0, angular)
            except Exception as exc:
                self._stop_nav2_escape_wait(
                    nav, f'Lethal start escape rotation failed: {exc}')
            return
        if footprint_clear:
            self._resume_nav2_after_escape(nav)
            return
        if stage == 'rotate':
            self._fallback_nav2_scan_escape(
                nav, local_message, local_pose, global_message, pose)
            return
        self._stop_nav2_escape_wait(nav, 'Lethal start scan found no safe retry')

    def _fallback_nav2_scan_escape(self, nav, local_message, local_pose,
                                   global_message, pose):
        preferred = nav.get('escape_path_heading', pose['yaw'])
        candidate = lethal_escape_candidate(
            local_message,
            local_pose,
            global_message,
            pose,
            self.nav2_obstacle_settings,
            preferred_heading=preferred,
        )
        with self.lock:
            if self.nav is not nav:
                return
            if candidate is None:
                nav['state'] = 'blocked_waiting'
                nav['obstacle_retry_after'] = None
                return
            nav['escape_stage'] = 'scan_rotate'
            nav['escape_heading'] = candidate['heading']
            nav['escape_deadline'] = (
                time.monotonic()
                + self.nav2_obstacle_settings['escape_max_s']
            )

    def _begin_nav2_hold(self, nav):
        with self.lock:
            if self.nav is not nav or nav['state'] not in ('accepting', 'navigating'):
                return
            now = time.monotonic()
            nav['state'] = 'holding'
            nav['obstacle_hold_active'] = True
            nav['obstacle_hold_until'] = now + self.nav2_obstacle_settings['hold_s']
            nav['obstacle_cancel_done'] = False
            nav['obstacle_attempts'] = max(1, nav['obstacle_attempts'])
            nav['last_obstacle_detected'] = True
            handle = nav.get('handle')
        if handle is not None and handle.accepted:
            self._request_nav2_cancel(nav, handle)

    def _request_nav2_cancel(self, nav, handle):
        try:
            future = handle.cancel_goal_async()
            attempt = int(nav.get('attempt', 0))
            future.add_done_callback(
                lambda result: self._nav2_cancel_response(nav, result, attempt))
        except Exception as exc:
            with self.lock:
                if self.nav is nav:
                    nav['obstacle_cancel_done'] = False
                    self.last_error = f'Nav2 cancel request failed: {exc}'

    def _nav2_cancel_response(self, nav, future, attempt):
        try:
            response = future.result()
            if not getattr(response, 'goals_canceling', []):
                with self.lock:
                    if self.nav is nav and nav.get('attempt') == attempt:
                        nav['obstacle_cancel_done'] = False
                        self.last_error = 'Nav2 did not acknowledge obstacle hold cancellation'
        except Exception as exc:
            with self.lock:
                if self.nav is nav and nav.get('attempt') == attempt:
                    nav['obstacle_cancel_done'] = False
                    self.last_error = f'Nav2 cancel response failed: {exc}'

    def _nav2_obstacle_tick(self):
        with self.lock:
            nav = self.nav
            settings = self.nav2_obstacle_settings
            if nav is None or nav.get('mode') != 'nav2':
                return
            if not settings['enabled']:
                if (nav.get('state') == 'waiting_retry'
                        and nav.get('planning_retry')
                        and nav.get('obstacle_retry_after') is not None
                        and time.monotonic() >= nav['obstacle_retry_after']):
                    if nav.get('obstacle_attempts', 0) >= settings['max_attempts']:
                        nav['state'] = 'blocked_waiting'
                        nav['obstacle_retry_after'] = None
                    else:
                        nav['obstacle_attempts'] = (
                            nav.get('obstacle_attempts', 0) + 1)
                        nav['attempt'] += 1
                        self._start_nav2_planning_locked(nav)
                return
            if not nav.get('obstacle_gate_enabled'):
                return
            escaping = nav.get('state') == 'escaping'
            rotation_escaping = nav.get('state') == 'rotation_escaping'
            rotating_final = nav.get('state') == 'rotating_final'
        if rotating_final:
            return
        if escaping:
            self._nav2_lethal_escape_tick(nav)
            return
        if rotation_escaping:
            self._nav2_rotation_escape_tick(nav)
            return
        detected = self._forward_obstacle_snapshot()
        now = time.monotonic()
        with self.lock:
            if self.nav is not nav:
                return
            if detected is not None:
                if detected['detected']:
                    nav['last_obstacle_detected'] = True
                    nav['obstacle_clear_since'] = None
                elif nav['obstacle_clear_since'] is None:
                    nav['obstacle_clear_since'] = now
                elif (now - nav['obstacle_clear_since']
                      >= settings['clear_reset_s']):
                    nav['last_obstacle_detected'] = False
                    nav['obstacle_hold_completed'] = False
                    nav['obstacle_attempts'] = 0
                    nav['rotation_escape_attempts'] = 0
                    if nav['state'] == 'blocked_waiting':
                        nav['state'] = 'waiting_retry'
                        nav['obstacle_retry_after'] = now
                        nav['planning_retry'] = True
            state = nav['state']
            if (state in ('accepting', 'navigating')
                    and detected is not None and detected['detected']
                    and not nav['obstacle_hold_completed']):
                self._begin_nav2_hold(nav)
                return
            if (state == 'holding'
                    and now >= nav['obstacle_hold_until']
                    and nav['obstacle_cancel_done']):
                nav['obstacle_hold_active'] = False
                nav['obstacle_hold_completed'] = True
                nav['attempt'] += 1
                nav['planning_retry'] = True
                self._start_nav2_planning_locked(nav)
            elif (state == 'waiting_retry'
                    and nav['obstacle_retry_after'] is not None
                    and now >= nav['obstacle_retry_after']):
                if nav['obstacle_attempts'] >= settings['max_attempts']:
                    nav['state'] = 'blocked_waiting'
                    nav['obstacle_retry_after'] = None
                else:
                    nav['attempt'] += 1
                    nav['planning_retry'] = True
                    self._start_nav2_planning_locked(nav)

    def _nav2_speed_limit_tick(self):
        settings = self.nav2_speed_limit_settings
        if not settings['enabled'] or self.speed_limit_pub is None:
            return
        with self.lock:
            nav = self.nav
            message = self.global_costmap
            received = self.global_costmap_received
            pose = dict(self.pose) if self.pose is not None else None
        if nav is None or nav.get('mode') != 'nav2':
            desired = 100
        else:
            if (message is None or pose is None
                    or message.header.frame_id.lstrip('/') != 'map'
                    or self._costmap_age(message, received) > 1.5):
                return
            desired = (
                settings['percentage']
                if cost_at_heading(
                    message, pose,
                    settings['cost_threshold'],
                    settings['lookahead_m'],
                )
                else 100
            )
        if desired == self.last_speed_limit_percentage:
            return
        try:
            limit = self.speed_limit_type()
            limit.percentage = desired
            self.speed_limit_pub.publish(limit)
        except Exception:
            return
        self.last_speed_limit_percentage = desired

    def _finish(self, nav, status, message):
        with self.lock:
            if self.nav is not nav:
                return
            if nav.get('timeout'):
                status, message = 'error', 'Navigation timed out; cancellation requested'
            self.nav = None
            result = {'status': status, 'message': message, 'target': nav['target']}
            if nav.get('mode') == 'route':
                result.update(
                    mode='route',
                    route_name=nav.get('route_name'),
                    start_tag=nav.get('route_start_tag'),
                    target_tag=nav.get('route_target_tag'),
                    completed_tags=list(nav.get('route_completed', [])),
                )
            self.last_navigation = {'action_id': nav['action_id'], **result}
        threading.Thread(target=self._notify, args=(nav['action_id'], status, result), daemon=True).start()

    @staticmethod
    def _notify(action_id, status, result):
        import ssl
        from urllib.parse import urlsplit
        import urllib.request

        endpoint = os.environ.get('AGENT_CORE_URL', 'https://localhost:15678').rstrip('/')
        try:
            parsed = urlsplit(endpoint)
            if parsed.scheme != 'https' or not parsed.hostname or parsed.username is not None:
                raise ValueError('AGENT_CORE_URL must be an HTTPS URL without user credentials')
            ca_file = os.environ.get('AGENT_CORE_CA_CERT') or None
            local_cert = ca_file is None and parsed.hostname in ('localhost', '127.0.0.1', '::1')
            if local_cert:
                ca_file = '/opt/phanthy-motus/data/certs/cert.pem'
            context = ssl.create_default_context(cafile=ca_file)
            if local_cert:
                # Use only the shared self-signed certificate as the loopback
                # trust anchor. Its name is phanthy-motus, not localhost.
                context.check_hostname = False
        except (OSError, ValueError) as exc:
            print(f'[controlled_spatial] completion callback {action_id} TLS setup failed: {exc}', flush=True)
            return
        payload = json.dumps({'action_id': action_id, 'status': status, 'result': result,
                              'tool': 'controlled_spatial', 'ts': time.time()}).encode()
        request = urllib.request.Request(endpoint + '/api/acp/complete', data=payload,
                                         headers={'Content-Type': 'application/json'})
        for attempt in range(3):
            try:
                with urllib.request.urlopen(request, timeout=3, context=context):
                    return
            except Exception as exc:
                if attempt == 2:
                    print(f'[controlled_spatial] completion callback {action_id} failed: {exc}', flush=True)
                else:
                    time.sleep(0.5)

    def stop_nav(self):
        with self.lock:
            self.stop_generation += 1
            nav = self.nav
            if not nav:
                return {'state': 'idle'}
            prior_state = nav.get('state')
            nav['state'] = 'canceling'
            local_executor = nav.get('mode') in ('straight', 'route')
            if local_executor:
                nav['cancel_event'].set()
                thread = nav.get('thread')
                action_id = nav['action_id']
                handle = None
            else:
                thread = None
                action_id = nav['action_id']
                handle = nav.get('handle')
        if local_executor:
            self._stop_straight_cmd()
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=2.0)
            with self.lock:
                if self.nav is nav:
                    return {
                        'state': 'error',
                        'error': 'Local navigation did not stop within 2 seconds',
                    }
            return {'state': 'idle', 'cancelled_nav': True, 'action_id': action_id}
        if prior_state in ('escaping', 'rotation_escaping'):
            self._stop_escape_cmd()
            message = (
                'Navigation cancelled during startup rotation escape'
                if prior_state == 'rotation_escaping'
                else 'Navigation cancelled during lethal start escape'
            )
            self._finish(nav, 'cancelled', message)
            return {'state': 'idle', 'cancelled_nav': True, 'action_id': action_id}
        if prior_state == 'planning':
            event = nav.get('planning_cancel_event')
            thread = nav.get('planning_thread')
            if event is not None:
                event.set()
            if thread is not None and thread is not threading.current_thread():
                settings = self.nav2_path_preflight_settings
                thread.join(timeout=settings['request_timeout_s'] + 1.0)
            if thread is not None and thread.is_alive():
                return {
                    'state': 'error',
                    'error': 'Path planning did not stop; retry stop_nav',
                }
            self._finish(
                nav, 'cancelled',
                'Navigation cancelled during path planning')
            return {'state': 'idle', 'cancelled_nav': True,
                    'action_id': action_id}
        if prior_state == 'pre_rotating':
            event = nav.get('pre_rotation_cancel_event')
            if event is not None:
                event.set()
            self._stop_straight_cmd()
            thread = nav.get('pre_rotation_thread')
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=2.0)
            self._finish(
                nav, 'cancelled',
                'Navigation cancelled during startup rotation',
            )
            return {'state': 'idle', 'cancelled_nav': True,
                    'action_id': action_id}
        if prior_state == 'rotating_final':
            event = nav.get('final_yaw_cancel_event')
            if event is not None:
                event.set()
            self._stop_straight_cmd()
            thread = nav.get('final_yaw_thread')
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=2.0)
            self._finish(
                nav, 'cancelled',
                'Navigation cancelled during final yaw rotation',
            )
            return {'state': 'idle', 'cancelled_nav': True,
                    'action_id': action_id}
        if (nav.get('mode') == 'nav2'
                and prior_state in ('holding', 'waiting_retry', 'blocked_waiting')
                and (handle is None or not getattr(handle, 'accepted', False))):
            self._finish(nav, 'cancelled', 'Navigation cancelled while waiting for obstacle')
            return {'state': 'idle', 'cancelled_nav': True, 'action_id': action_id}
        if handle is not None and handle.accepted:
            response = self._wait(handle.cancel_goal_async(), 5)
            if not response.goals_canceling:
                with self.lock:
                    if self.nav is nav:
                        return {'state': 'error', 'error': 'Nav2 did not acknowledge cancellation; check navigation status'}
        return {'state': 'canceling', 'action_id': action_id}

    def _watchdog(self):
        with self.lock:
            nav = self.nav
            if nav is None or nav.get('timeout'):
                return
            if (nav.get('mode') == 'nav2'
                    and nav.get('state') in (
                        'holding', 'waiting_retry', 'blocked_waiting',
                        'escaping', 'rotation_escaping', 'planning', 'pre_rotating',
                        'rotating_final')):
                return
            mode = nav.get('mode')
            timeout_s = (
                self.straight_settings['route_timeout_s']
                if mode == 'route'
                else self.config.get('navigation_timeout_s', 180)
            )
            if time.monotonic() - nav['started'] <= timeout_s:
                return
            nav.update(timeout=True, state='canceling')
            local_executor = mode in ('straight', 'route')
            if local_executor:
                nav['cancel_event'].set()
                handle = None
            else:
                handle = nav.get('handle')
        if local_executor:
            self._stop_straight_cmd()
            self.last_error = 'Navigation timed out; local executor cancellation requested'
            return
        if handle is not None and handle.accepted:
            handle.cancel_goal_async()
        # Remain busy until Nav2 reports terminal status; never claim the robot stopped.
        self.last_error = 'Navigation timed out; waiting for Nav2 cancellation result'

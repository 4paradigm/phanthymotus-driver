"""Resolve camera declarations and maintain watch confirmation across frames."""

from dataclasses import dataclass
import math

from .geometry import analyze_depth
from .schemas import DEPTH_HEIGHT, DEPTH_WIDTH, Hazard


def resolve_intrinsics(width, height, matrix=None, *, hfov=None, vfov=None,
                       cx=None, cy=None, centered=False):
    if (width, height) != (DEPTH_WIDTH, DEPTH_HEIGHT):
        return None
    try:
        if matrix is not None:
            fx, fy, cx, cy = matrix[0], matrix[4], matrix[2], matrix[5]
        else:
            if not (0 < hfov < math.pi and 0 < vfov < math.pi):
                return None
            fx, fy = width / (2 * math.tan(hfov / 2)), height / (2 * math.tan(vfov / 2))
            if centered:
                cx = (width - 1) / 2 if cx is None else cx
                cy = (height - 1) / 2 if cy is None else cy
        if not all(math.isfinite(value) for value in (fx, fy, cx, cy)):
            return None
        if min(fx, fy) <= 0 or not (0 <= cx < width and 0 <= cy < height):
            return None
    except (IndexError, TypeError, ValueError):
        return None
    return dict(fx=float(fx), fy=float(fy), cx=float(cx), cy=float(cy),
                width=width, height=height)


def declared_intrinsics(declarations, topic, optical_frame):
    """Accept explicitly rectified, source-bound metadata provided by the bundle."""
    for declaration in declarations:
        if (declaration.get("topic") != topic or not declaration.get("rectified")
                or declaration.get("frame_id") != optical_frame):
            continue
        matrix = declaration.get("K")
        if matrix is None and "fx" in declaration and "fy" in declaration:
            matrix = (declaration["fx"], 0, declaration.get("cx"),
                      0, declaration["fy"], declaration.get("cy"))
        horizontal = declaration.get("half_fov_rad")
        vertical = declaration.get("half_fov_v_rad")
        return resolve_intrinsics(
            declaration.get("width"), declaration.get("height"), matrix,
            hfov=2 * horizontal if isinstance(horizontal, (int, float)) else None,
            vfov=2 * vertical if isinstance(vertical, (int, float)) else None,
            cx=declaration.get("cx"), cy=declaration.get("cy"),
            centered=declaration.get("centered") is True)
    return None


def process(payload, stamp, intrinsics, reference, config):
    frame, transform, up = reference
    return analyze_depth(payload, stamp=stamp, intrinsics=intrinsics,
                         frame=frame, camera_to_output=transform, up=up, config=config)


@dataclass
class _Track:
    event: Hazard
    hits: int = 1
    missed: int = 0
    confirmed: bool = False


def _distance(first, second):
    angle = math.radians(first["bearing_deg"] - second["bearing_deg"])
    a, b = first["range_m"], second["range_m"]
    return math.hypot(a - b, 2 * math.sqrt(a * b) * math.sin(angle / 2))


class HazardTracker:
    """Associate events one-to-one in the observable bearing/range plane."""

    def __init__(self, confirm_frames, release_frames):
        self.confirm = confirm_frames
        self.release = release_frames
        self.tracks = []

    def clear(self):
        self.tracks.clear()

    def update(self, events):
        pairs = []
        for track_index, track in enumerate(self.tracks):
            for event_index, event in enumerate(events):
                if track.event["kind"] == event["kind"]:
                    distance = _distance(track.event, event)
                    if distance <= 0.20:
                        pairs.append((distance, track_index, event_index))
        matches, used = {}, set()
        for _, track_index, event_index in sorted(pairs):
            if track_index not in matches and event_index not in used:
                matches[track_index] = event_index
                used.add(event_index)

        active = []
        for index, track in enumerate(self.tracks):
            if index in matches:
                track.event = events[matches[index]]
                track.hits += 1
                track.missed = 0
                track.confirmed |= track.hits >= self.confirm
                active.append(track)
            elif track.confirmed:
                track.missed += 1
                if track.missed < self.release:
                    active.append(track)
        active.extend(_Track(event, confirmed=self.confirm == 1)
                      for index, event in enumerate(events) if index not in used)
        self.tracks = active
        return [track.event for track in active if track.confirmed]

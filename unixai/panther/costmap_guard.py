"""Obstacle check for base motion the vendor Nav2 behaviors cannot run (sideways moves).

Same rule and same data as the vendor behavior server's own collision check:
the outline of ``/local_costmap/published_footprint``, moved along the path,
must not touch a cell of ``/local_costmap/costmap_raw`` that is lethal (254) or
unknown (255), nor leave the map. Missing, stale or mismatched data counts as
blocked. The check reads the vendor topics only; it changes nothing in Nav2.
"""

from __future__ import annotations

import math
import threading
import time

from contracts import fresh

LETHAL = 254  # nav2_costmap_2d LETHAL_OBSTACLE; 255 is NO_INFORMATION


class CostmapGuard:
    def __init__(self, max_age_s: float):
        self.max_age_s = max_age_s
        self._lock = threading.Lock()
        self._costmap = self._footprint = None

    def on_costmap(self, msg):
        with self._lock:
            self._costmap = (msg, time.monotonic())

    def on_footprint(self, msg):
        with self._lock:
            self._footprint = (msg, time.monotonic())

    def problem(self, odom_frame: str) -> str | None:
        """Why the vendor data cannot be used now, or None."""
        with self._lock:
            entries = {"costmap": self._costmap, "footprint": self._footprint}
        for name, entry in entries.items():
            if entry is None:
                return f"no local {name} received from vendor Nav2"
            if not fresh(entry[1], self.max_age_s):
                return f"the local {name} is older than {self.max_age_s:g} s"
            if entry[0].header.frame_id != odom_frame:
                return f"the local {name} is in frame {entry[0].header.frame_id!r}, /odom in {odom_frame!r}"
        if len(entries["footprint"][0].polygon.points) < 3:
            return "the vendor footprint is not a polygon"
        return None

    def outline(self, pose) -> list[tuple[float, float]]:
        """The published footprint in the body frame of ``pose`` (base standing still)."""
        with self._lock:
            points = self._footprint[0].polygon.points
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return [((p.x - x) * c + (p.y - y) * s, -(p.x - x) * s + (p.y - y) * c) for p in points]

    def blocked(self, outline, pose, heading: float, distance: float) -> float | None:
        """Metres to the first collision when ``pose`` slides ``distance`` along ``heading``, else None.

        The current position itself is not tested, as in Nav2, so a return
        touching the trailing side does not stop the base from leaving it.
        """
        with self._lock:
            msg = self._costmap[0]
        meta, data = msg.metadata, msg.data
        res, width, height = meta.resolution, meta.size_x, meta.size_y
        ox, oy = meta.origin.position.x, meta.origin.position.y
        c, s = math.cos(pose[2]), math.sin(pose[2])
        corners = [(pose[0] + px * c - py * s, pose[1] + px * s + py * c) for px, py in outline]
        border = []
        for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
            n = max(1, math.ceil(math.hypot(bx - ax, by - ay) / (res / 2)))
            border += [(ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(n)]
        steps = max(1, math.ceil(distance / res))
        for step in range(1, steps + 1):
            ahead = distance * step / steps
            dx, dy = ahead * math.cos(heading) - ox, ahead * math.sin(heading) - oy
            for bx, by in border:
                mx, my = math.floor((bx + dx) / res), math.floor((by + dy) / res)
                if not (0 <= mx < width and 0 <= my < height) or data[my * width + mx] >= LETHAL:
                    return ahead
        return None

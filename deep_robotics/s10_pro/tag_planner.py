"""Local tag navigation. All distances in metres, yaw in radians."""
import heapq
import math
import time


def route(free, start, goal, limit=40000):
    """A* on footprint-cleared cells. Never cut an occupied corner."""
    if start not in free or goal not in free:
        return []
    queue = [(0, 0, start)]
    parent = {start: None}
    costs = {start: 0}
    while queue and limit:
        _, cost, cell = heapq.heappop(queue)
        if cost != costs[cell]:
            continue
        limit -= 1
        if cell == goal:
            path = []
            while cell is not None:
                path.append(cell)
                cell = parent[cell]
            return path[::-1]
        x, y = cell
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                dest = x + dx, y + dy
                if dest not in free or (x+dx, y) not in free or (x, y+dy) not in free:
                    continue
                new = cost + math.hypot(dx, dy)
                if new < costs.get(dest, math.inf):
                    parent[dest], costs[dest] = cell, new
                    heapq.heappush(queue, (new + math.dist(dest, goal), new, dest))
    return []


def clearance(known_free, obstacles, radius):
    free = set(known_free)
    for x, y in obstacles:
        for dx in range(-radius, radius+1):
            for dy in range(-radius, radius+1):
                if dx*dx + dy*dy <= radius*radius:
                    free.discard((x+dx, y+dy))
    return free


class Tracker:
    """10 Hz feedback loop. Input grid uses map axes and 10 cm cells."""
    def __init__(self, target, speed):
        self.target = target
        self.cap = min(.18, speed * .25)
        self.v = self.w = 0.

    def step(self, pose, free, dt=.1):
        x, y, yaw = pose
        gx, gy, heading = self.target
        if not all(map(math.isfinite, (*pose, *self.target))) or not 0 < dt <= .2:
            return "INVALID_SAMPLE", 0., 0.
        start = round(10*x), round(10*y)
        goal = round(10*gx), round(10*gy)
        path = route(free, start, goal)
        if not path:
            self.v = self.w = 0.
            return "BLOCKED", 0., 0.
        dist = math.hypot(gx-x, gy-y)
        near = dist <= .12
        px, py = path[min(2, len(path)-1)]
        angle = heading if near else math.atan2(py/10-y, px/10-x)
        err = math.remainder(angle-yaw, math.tau)
        clamp = lambda a, b: max(-b, min(a, b))
        desired = min(self.cap, .55*dist)*max(0., 1-abs(err)/.55)
        self.v += clamp((0 if near else desired)-self.v, .12*dt)
        self.w += clamp(clamp(1.4*err, .32)-self.w, .55*dt)
        if near and abs(err) < .07 and self.v < .01 and abs(self.w) < .1:
            return "ARRIVED", 0., 0.
        # Reject a command if the braking corridor leaves certified free space.
        for i in range(1, 7):
            length = i/6*(self.v*.25+self.v**2/.24)
            if (round(10*(x+length*math.cos(yaw))), round(10*(y+length*math.sin(yaw)))) not in free:
                self.v = self.w = 0.
                return "BLOCKED", 0., 0.
        return "TRACKING", self.v, self.w


def follow(io, active, target, speed, cancelled):
    """Adapter supplies time-aligned localization and live, inflated free cells.
    The base must independently expire each twist after 200 ms.
    """
    tracker = Tracker(target, speed)
    start = time.monotonic()
    last = start-.1
    try:
        while time.monotonic()-start < 180:
            if cancelled():
                return dict(ok=False, code="CANCELLED")
            stamp, name, pose, free = io.snapshot()
            now = time.monotonic()
            if name != active or not 0 <= now-stamp <= .25 or pose is None:
                return dict(ok=False, code="STALE_OR_INVALID_NAV_DATA")
            state, v, w = tracker.step(pose, free, now-last)
            last = now
            if state != "TRACKING":
                return dict(ok=state=="ARRIVED", code=state)
            if cancelled() or time.monotonic()-stamp > .25:
                return dict(ok=False, code="INTERRUPTED")
            io.twist(v, w, ttl=.2)
            time.sleep(max(0, now+.1-time.monotonic()))
        return dict(ok=False, code="TIMEOUT")
    finally:
        io.stop()

"""ROS-free collision checks on link capsules, in metres and radians."""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, replace
from typing import Protocol

import numpy as np

MAX_SAMPLES = 8000
_CONTACT_MARGIN_M = .010


def _dot(a, b):
    return np.einsum("...i,...i->...", a, b)


def _div(n, d):
    return n / np.where(d == 0, 1.0, d)


def segment_segment_distance(a, b, c, d):
    """Euclidean distance for broadcastable (..., 3) segment endpoints."""
    a, b, c, d = (np.asarray(x, dtype=float) for x in (a, b, c, d))
    u, v, w = b - a, d - c, c - a

    def point_segment(p, direction, norm2):
        t = np.clip(_div(_dot(p, direction), norm2), 0, 1)
        r = p - t[..., None] * direction
        return _dot(r, r)

    # Boundary minima, valid also for zero lengths or parallel lines.
    uu, vv = _dot(u, u), _dot(v, v)
    best = np.minimum(np.minimum(point_segment(w, u, uu), point_segment(w + v, u, uu)),
                      np.minimum(point_segment(-w, v, vv), point_segment(u - w, v, vv)))
    # Interior stationary point. Avoid cancellation in uu*vv - uv**2.
    def cross(p, q):
        # Last axis is always XYZ. Avoid three np.cross axis-dispatch passes.
        x, y, z = p[..., 0], p[..., 1], p[..., 2]
        a, b, c = q[..., 0], q[..., 1], q[..., 2]
        return np.stack((y*c - z*b, z*a - x*c, x*b - y*a), axis=-1)

    n = cross(u, v)
    nn = _dot(n, n)
    s, t = _dot(cross(w, v), n), _dot(cross(w, u), n)
    interior = (nn > 0) & (s >= 0) & (s <= nn) & (t >= 0) & (t <= nn)
    return np.sqrt(np.where(interior, np.minimum(best, _div(_dot(w, n)**2, nn)), best))


def segment_box_distance(a, b, center, half_extents, rotation_matrix=None):
    """Exact distance to a solid AABB or OBB; rotation maps box to world."""
    a, b = np.asarray(a, float) - center, np.asarray(b, float) - center
    if rotation_matrix is not None:
        a = np.einsum("...i,...ij->...j", a, rotation_matrix)
        b = np.einsum("...i,...ij->...j", b, rotation_matrix)
    a, b, h = np.broadcast_arrays(a, b, np.asarray(half_extents, float))
    v = b - a
    # Six slab crossings partition [0,1] into at most seven pieces. On
    # each, squared distance is quadratic on the axes outside the box.
    cuts = np.concatenate((_div(-h - a, v), _div(h - a, v)), axis=-1)
    ends = np.ones_like(cuts[..., :1])
    cuts = np.concatenate((ends - 1, np.sort(np.clip(cuts, 0, 1)), ends), axis=-1)
    lo, hi = cuts[..., :-1], cuts[..., 1:]
    a, v, h = (x[..., None, :] for x in (a, v, h))
    mid = a + (0.5 * (lo + hi))[..., None] * v
    active = np.where(np.abs(mid) > h, v, 0.0)
    t = np.clip(_div(_dot(np.copysign(h, mid) - a, active), _dot(active, active)), lo, hi)
    r = np.maximum(np.abs(a + t[..., None] * v) - h, 0.0)
    return np.sqrt(np.min(_dot(r, r), axis=-1))


def _edge_normal(mid, direction, h, r):
    """Closest-point residual for a segment in a Z-aligned cylinder frame."""
    x, y, z = mid
    dx, dy, dz = direction

    def residual(t):
        u, v, w = x + t * dx, y + t * dy, z + t * dz
        rho = math.hypot(u, v)
        scale = (rho - r) / rho if rho > r else 0.0
        return u * scale, v * scale, w - min(h, max(-h, w))

    def derivative(normal):
        return dx * normal[0] + dy * normal[1] + dz * normal[2]

    # Squared distance is convex; its half derivative is the residual
    # dotted with the segment direction, including at cap/rim transitions.
    lo, hi = -1., 1.
    start, end = residual(lo), residual(hi)
    if derivative(start) >= 0:
        return start
    if derivative(end) <= 0:
        return end
    for _ in range(55):
        t = (lo + hi) * .5
        if derivative(residual(t)) < 0:
            lo = t
        else:
            hi = t
    normal = residual((lo + hi) * .5)
    # An interior closest normal is perpendicular to the edge. Restore
    # that constraint before normalizing a potentially tiny residual.
    scale = derivative(normal) / (dx * dx + dy * dy + dz * dz)
    return normal[0] - dx * scale, normal[1] - dy * scale, normal[2] - dz * scale


# Midpoints in box coordinates: one coordinate free, two fixed at ±1.
_EDGE_MIDS = np.array([np.roll((0., a, b), i) for i in range(3)
                       for a in (-1., 1.) for b in (-1., 1.)])


def _box_edge_normals(center, edges, h, r):
    """Closest residuals for all twelve segments in the cylinder frame."""
    mid = center + _EDGE_MIDS @ edges
    direction = np.repeat(edges, 4, axis=0)
    x, y, z = mid.T
    dx, dy, dz = direction.T

    def residual(t):
        u, v, w = x + t * dx, y + t * dy, z + t * dz
        scale = 1. - r / np.maximum(r, np.hypot(u, v))
        return np.stack((u * scale, v * scale, w - np.clip(w, -h, h)), axis=1)

    start, end = residual(-1.), residual(1.)
    left = _dot(start, direction) >= 0
    right = _dot(end, direction) <= 0
    interior = ~(left | right)
    normals = np.where(left[:, None], start, end)
    if interior.any():
        # Only an edge minimum outside both the disk and the axial interval
        # needs a rim solve. Otherwise the radial minimum already attains it.
        t = -_div(x * dx + y * dy, dx * dx + dy * dy)
        t = np.clip(t, -1., 1.)
        rim = interior & (np.abs(z + t * dz) > h)
        if rim.any():
            # Bisect the monotone half-derivative for all rim cases together.
            # Keep precision for nearly tangent edges before normalizing.
            lo, hi = np.full_like(t, -1.), np.ones_like(t)
            slope, intercept = dx * dx + dy * dy, x * dx + y * dy
            for _ in range(44):
                s = (lo + hi) * .5
                rho = np.hypot(x + s * dx, y + s * dy)
                w = z + s * dz
                derivative = (slope * s + intercept) * (1. - r / np.maximum(r, rho))
                derivative += dz * (w - np.clip(w, -h, h))
                move = derivative < 0
                lo, hi = np.where(move, s, lo), np.where(move, hi, s)
            t = np.where(rim, (lo + hi) * .5, t)
        n = residual(t)
        n -= (_dot(n, direction) / _dot(direction, direction))[:, None] * direction
        normals[interior] = n[interior]
    return normals


def _cylinder_distance(axis, h, r, offset, generators):
    """Distance to a centred segment (one half-vector) or OBB (three).

    If disjoint, the closest box point is on a face interior, or belongs
    to an edge (including endpoints). Thus a separating normal attaining
    the distance is a face normal or a closest cylinder-edge residual.
    Evaluate *support gaps*, not primal distances: even an inaccurate
    candidate can only underestimate clearance, never certify a collision
    as clear. For overlapping solids every support gap is nonpositive.
    """
    u = np.array([-axis[1], axis[0], 0.]) if abs(axis[2]) < .9 else np.array([0., -axis[2], axis[1]])
    u /= np.linalg.norm(u)
    frame = np.stack((u, np.cross(axis, u), axis), axis=1)
    center = offset @ frame
    edges = generators @ frame
    if len(edges) == 1:
        normals = np.array([_edge_normal(center.tolist(), edges[0].tolist(), h, r)])
    else:
        # Dual axes are face normals even for rounded rotations. A positive
        # support gap attained inside the finite face is the exact distance.
        inverse = np.linalg.inv(edges)
        faces = inverse.T / np.linalg.norm(inverse.T, axis=1)[:, None]
        for i, n in enumerate(faces):
            d = n @ center
            radial = math.hypot(n[0], n[1])
            gap = abs(d) - sum(abs(edges @ n)) - h * abs(n[2]) - r * radial
            if gap <= 0:
                continue
            n = n if d >= 0 else -n
            scale = r / radial if radial else 0.
            point = np.array([n[0] * scale, n[1] * scale, h * np.sign(n[2])]) + gap * n
            coords = (point - center) @ inverse
            if abs(coords[i - 1]) < 1. and abs(coords[i - 2]) < 1.:
                return float(gap)
        normals = np.vstack((faces, _box_edge_normals(center, edges, h, r)))
    lengths = np.sqrt(_dot(normals, normals))
    gaps = np.abs(normals @ center) - np.abs(normals @ edges.T).sum(axis=1)
    gaps -= h * np.abs(normals[:, 2]) + r * np.hypot(normals[:, 0], normals[:, 1])
    distance = float(np.max(_div(gaps, lengths)))
    if not math.isfinite(distance):
        raise ValueError("invalid cylinder distance")
    return max(0., distance)


def _name(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("expected a nonempty name")


def _number(x, *, zero=False):
    if isinstance(x, (bool, np.bool_)) or not isinstance(x, (int, float, np.integer, np.floating)):
        raise ValueError("expected a number")
    if not math.isfinite(x) or x < 0 or (x == 0 and not zero):
        raise ValueError("invalid dimension or limit")


def _array(x, shape):
    a = np.asarray(x)
    if a.dtype.kind not in "iuf" or a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f"expected finite array of shape {shape}")
    return a.astype(float, copy=False)


def _rotation(r):
    if (not np.isfinite(r).all() or np.max(np.abs(r.swapaxes(-1, -2) @ r - np.eye(3))) > 1e-6
            or np.any(np.linalg.det(r) < 0)):
        raise ValueError("non-rigid rotation")


@dataclass(frozen=True)
class CapsuleSpec:
    link_name: str
    p0: tuple
    p1: tuple
    radius: float
    is_finger_tip: bool = False

    def __post_init__(self):
        _name(self.link_name)
        _number(self.radius)
        if not isinstance(self.is_finger_tip, bool):
            raise ValueError("invalid finger tip flag")
        for field in ("p0", "p1"):
            object.__setattr__(self, field, tuple(_array(getattr(self, field), (3,))))


@dataclass(frozen=True)
class StaticObstacle:
    name: str
    center: tuple
    half_extents: tuple
    rotation_matrix: tuple | None = None
    margin_m: float = 0.015

    def __post_init__(self):
        _name(self.name)
        _number(self.margin_m, zero=True)
        object.__setattr__(self, "center", tuple(_array(self.center, (3,))))
        h = _array(self.half_extents, (3,))
        if np.any(h <= 0):
            raise ValueError("invalid half extents")
        object.__setattr__(self, "half_extents", tuple(h))
        if self.rotation_matrix is not None:
            r = _array(self.rotation_matrix, (3, 3))
            _rotation(r)
            object.__setattr__(self, "rotation_matrix", tuple(map(tuple, r)))


@dataclass(frozen=True)
class ContactableObject:
    """Three box half-extents, or (radius, full height) enclosed by an AABB."""
    name: str
    center: tuple
    half_extents_or_radius_height: tuple
    approach_speed_scale: float = 0.35
    max_gripper_force: int = 40

    def __post_init__(self):
        _name(self.name)
        object.__setattr__(self, "center", tuple(_array(self.center, (3,))))
        dims = tuple(self.half_extents_or_radius_height)
        if len(dims) not in (2, 3) or self.approach_speed_scale > 1:
            raise ValueError("invalid shape or approach scale")
        if type(self.max_gripper_force) is not int or self.max_gripper_force <= 0:
            raise ValueError("max_gripper_force must be a positive integer")
        for x in (*dims, self.approach_speed_scale):
            _number(x)
        object.__setattr__(self, "half_extents_or_radius_height", dims)


def _unit_axis(value):
    axis = _array(value, (3,))
    if any(isinstance(x, (bool, np.bool_)) for x in value) or abs(np.linalg.norm(axis) - 1.0) > 1e-8:
        raise ValueError("held axis must be a unit vector")
    return axis


@dataclass(frozen=True)
class HeldObjectSpec:
    """TCP-centred offset and axial half-length; cylinder ends are flat."""
    arm: str
    offset_in_tcp: tuple
    half_length: float
    radius: float
    axis_in_tcp: tuple | None = None
    shape: str = "capsule"

    def __post_init__(self):
        _name(self.arm)
        if type(self.shape) is not str or self.shape not in ("capsule", "cylinder"):
            raise ValueError("held shape must be capsule or cylinder")
        _number(self.half_length, zero=True)
        _number(self.radius)
        object.__setattr__(self, "offset_in_tcp", tuple(_array(self.offset_in_tcp, (3,))))
        if self.axis_in_tcp is not None:
            object.__setattr__(self, "axis_in_tcp", tuple(_unit_axis(self.axis_in_tcp)))

    def half_axis(self, default_axis):
        """TCP-frame displacement from capsule centre to a segment endpoint."""
        axis = default_axis if self.axis_in_tcp is None else self.axis_in_tcp
        return np.asarray(axis) * self.half_length


class DynamicIntrusionProvider(Protocol):
    def __call__(self) -> dict: ...


@dataclass(frozen=True)
class SafetyCheckResult:
    safe: bool
    kind: str
    min_clearance_m: float = math.inf
    closest_pair: tuple[str, str] = ("", "")
    violating_step: int | None = None
    in_contactable_approach: bool = False
    recommended_speed_scale: float = 1.0
    max_gripper_force: int | None = None
    reason: str = ""

    def to_dict(self):
        data = asdict(self)
        if not math.isfinite(self.min_clearance_m):
            data["min_clearance_m"] = None
        return data


@dataclass
class _BufferRetreat:
    """Initial unloaded static-margin violations only. A cleared pair cannot return."""
    active: dict | None = None

    def apply(self, i, j, gap, margins, n):
        previous = self.active
        self.active = {}  # Also retire pairs culled by the broad phase.
        # Tiny and zero margins can leave an unsafe physical gap even when
        # the ordinary check passes. Apply the floor only to those rows.
        for k in np.flatnonzero((j < n) & (gap <= .0001 + 1e-12)):
            margin = margins[j[k]]
            raw = gap[k] + margin
            if raw <= .0001 + 1e-12:
                gap[k] = min(gap[k], raw - .0001)
                continue
            if gap[k] > 1e-10 or margin <= 0:
                continue
            pair = i[k], j[k]
            if previous is not None and pair not in previous:
                continue
            start, peak = (raw, raw) if previous is None else previous[pair]
            if raw + 1e-12 >= max(start - .0001, peak - .0005):
                self.active[pair] = start, max(peak, raw)
                gap[k] = raw


@dataclass
class _LiftOff:
    """Conditional trajectory admission. Never shared with another check."""
    held: HeldObjectSpec
    supports: tuple = ()
    top: float = 0.
    previous: float = 0.
    bottom: float = 0.
    start: float = 0.
    sign: float = 0.
    origin: np.ndarray | None = None
    axis0: np.ndarray | None = None
    horizontal: bool = False

    def observe(self, center, axis):
        self.bottom = (center[2] - self.held.half_length * abs(axis[2])
                       - self.held.radius * math.hypot(*axis[:2]))
        if not self.supports:
            self.origin = center
            self.axis0 = axis.copy()
            self.horizontal = abs(axis[2]) <= math.sin(math.radians(3))
            self.sign = math.copysign(1., axis[2])
            self.start = self.bottom
        elif (not self._aligned(axis)
              or np.linalg.norm(center[:2] - self.origin[:2]) > .006
              or self.bottom < max(self.start, self.previous) - .001
              or self.bottom - self.top <= 1e-10):
            return False
        self.previous = self.bottom
        return True

    def _aligned(self, axis):
        if self.horizontal:
            return (abs(axis[2]) <= math.sin(math.radians(3))
                    and abs(float(axis @ self.axis0)) >= math.cos(math.radians(3)))
        return self.sign * axis[2] >= math.cos(math.radians(3))

    def identify(self, axis, scene, rows, boxes, gap, static_count):
        """Anchor the lower cap or level cylinder centre on a top. Adjacent
        coplanar panels must overlap the cap or projected barrel footprint."""
        if not self._aligned(axis):
            return
        _, names, centers, half, rotations, outer, margins = scene
        delta = self.held.half_length * axis
        center = self.origin if self.horizontal else self.origin - self.sign * delta
        candidates = []
        anchor = None
        for k in rows:
            j = boxes[k]
            if j >= static_count or gap[k] > 1e-10 or gap[k] + margins[j] <= 1e-10:
                continue
            # Structural wings can be geometrically identical to tabletops.
            if any(tag in names[j].lower() for tag in ("wing", "wall", "skirt", "ceiling")):
                continue
            R, h = rotations[j], half[j]
            top = centers[j, 2] + outer[j, 2]
            if (abs(R[2, 2] - 1.) >= 1e-6 or min(h[:2]) < min(h[2], self.held.radius)
                    or not 1e-10 < self.bottom - top <= margins[j] + 1e-10):
                continue
            # Invert the projection of the top face, not the box AABB.
            offset = center[:2] - centers[j, :2] - R[:2, 2] * h[2]
            xy = np.linalg.solve(R[:2, :2], offset)
            if self.horizontal:
                # The closest point to a seam may be interior to the axis segment.
                d = np.linalg.solve(R[:2, :2], delta[:2])
                overlaps = segment_box_distance(xy - d, xy + d, 0., h[:2]) < self.held.radius
            else:
                nearest = R[:2, :2] @ np.clip(xy, -h[:2], h[:2])
                overlaps = np.linalg.norm(offset - nearest) < self.held.radius * abs(axis[2])
            if overlaps:
                candidates.append((k, top))
                if np.all(np.abs(xy) <= h[:2] + 1e-12):
                    anchor = top
        if anchor is not None:
            rows = [k for k, top in candidates if abs(top - anchor) <= 1e-10]
            self.supports = tuple(boxes[rows])
            self.top = max(centers[j, 2] + outer[j, 2] for j in self.supports)
            gap[rows] += margins[boxes[rows]]


class CollisionGuard:
    """fk(q) maps each link (and active TCP) to a homogeneous world transform.

    Invalid configuration or FK raises: callers must never emit on exception.
    All per-pose working arrays are local; setters replace entire snapshots.
    """

    def __init__(self, capsules, fk, ignore_pairs=(), static_obstacles=(), contactable=(),
                 *, tcp_links=None, held_ignore_links=None, held_axis_in_tcp=(0, 0, 1),
                 dynamic_intrusion_provider: DynamicIntrusionProvider | None = None):
        self.capsules = tuple(capsules)
        if not self.capsules or not all(isinstance(c, CapsuleSpec) for c in self.capsules):
            raise ValueError("expected robot capsules")
        self.fk = fk
        self.dynamic_intrusion_provider = dynamic_intrusion_provider
        self.tcp_links = dict(tcp_links or {"left": "left_tcp", "right": "right_tcp"})
        self.held_ignore_links = {k: frozenset(v) for k, v in (held_ignore_links or {}).items()}
        self.held_axis_in_tcp = _unit_axis(held_axis_in_tcp).copy()
        self.held_object = None
        self._names = tuple(c.link_name for c in self.capsules)
        self._local = np.array([(c.p0, c.p1) for c in self.capsules])
        self._radius = np.array([c.radius for c in self.capsules], float)
        self._tips = np.array([c.is_finger_tip for c in self.capsules])
        self.ignore_pairs = frozenset(frozenset((a, b)) for a, b in ignore_pairs)
        pairs = [(i, j) for i, a in enumerate(self._names) for j, b in enumerate(self._names[:i])
                 if a != b and {a, b} not in self.ignore_pairs]
        self._pairs = np.array(pairs, dtype=int).reshape(-1, 2).T
        self.static_obstacles = tuple(static_obstacles)
        if not all(isinstance(o, StaticObstacle) for o in self.static_obstacles):
            raise ValueError("expected static obstacles")
        self.set_contactable(contactable)

    @property
    def contactable(self):
        return self._scene[0]

    def set_contactable(self, objects):
        objects = tuple(objects)
        boxes = list(self.static_obstacles)
        static_names = {o.name for o in boxes}
        for o in objects:
            if not isinstance(o, ContactableObject) or o.name in static_names:
                raise ValueError("invalid contactable object or static name conflict")
            h = o.half_extents_or_radius_height
            if len(h) == 2:
                h = (h[0], h[0], h[1] / 2)
            boxes.append(StaticObstacle(o.name, o.center, h, margin_m=0.0))
        rotations = np.array([np.eye(3) if o.rotation_matrix is None else o.rotation_matrix
                              for o in boxes], float).reshape(-1, 3, 3)
        half = np.array([o.half_extents for o in boxes], float).reshape(-1, 3)
        outer = np.einsum("nij,nj->ni", np.abs(rotations), half)
        self._scene = (objects, tuple(o.name for o in boxes),
                       np.array([o.center for o in boxes], float), half, rotations, outer,
                       np.array([o.margin_m for o in boxes], float))

    def set_holding(self, spec_or_none):
        if spec_or_none is not None:
            if not isinstance(spec_or_none, HeldObjectSpec) or spec_or_none.arm not in self.tcp_links:
                raise ValueError("expected a held object with a known TCP")
        self.held_object = spec_or_none

    def _intrusion(self):
        try:
            data = self.dynamic_intrusion_provider()
            source = data["source"]
            _name(source)
            distance = float(data["min_distance_m"])
            if not math.isfinite(distance) or not isinstance(data["intruded"], bool):
                raise ValueError("invalid intrusion report")
            if not data["intruded"]:
                return None
        except Exception:
            source, distance = "intrusion provider unavailable", 0.0
        return SafetyCheckResult(False, "dynamic_intrusion", distance, ("robot", source),
                                 reason=source, recommended_speed_scale=0.0)

    def check_pose(self, q, *, holding=None):
        return self._check_pose(q, holding)

    def _check_pose(self, q, holding, lift=None, final=False, retreat=None):
        if self.dynamic_intrusion_provider is not None:
            pause = self._intrusion()
            if pause is not None:
                return pause
        q = _array(q, (len(q),))
        if not q.size:
            raise ValueError("empty joint vector")
        held = self.held_object if holding is None or holding is True else holding
        if held is False:
            held = None
        if holding is True and held is None:
            raise ValueError("missing held object specification")
        names, radius, local = self._names, self._radius, self._local
        cylinder = False
        links = names
        left, right = self._pairs
        if held is not None:
            if not isinstance(held, HeldObjectSpec) or held.arm not in self.tcp_links:
                raise ValueError("unknown held object")
            links += (self.tcp_links[held.arm],)
            names += ("held_object",)
            radius = np.append(radius, held.radius)
            cylinder = held.shape == "cylinder"
            if not cylinder:
                delta = held.half_axis(self.held_axis_in_tcp)
                ends = [held.offset_in_tcp - delta, held.offset_in_tcp + delta]
                local = np.concatenate((local, [ends]))
            adjacent = self.held_ignore_links.get(held.arm, ())
            other = np.array([i for i, link in enumerate(self._names) if link not in adjacent], int)
            left = np.concatenate((left, np.full_like(other, len(self._names))))
            right = np.concatenate((right, other))

        frames = self.fk(q)
        transforms = _array([frames[name] for name in links], (len(links), 4, 4))
        rotation = transforms[:, :3, :3]
        _rotation(rotation)
        if np.any(np.abs(transforms[:, 3] - (0, 0, 0, 1)) > 1e-8):
            raise ValueError("invalid FK transform")
        world = np.empty((len(links), 2, 3))
        count = len(local)
        np.matmul(local, rotation[:count].swapaxes(1, 2), out=world[:count])
        world[:count] += transforms[:count, None, :3, 3]
        a, b = world[:, 0], world[:, 1]
        if cylinder:
            axis = rotation[-1] @ (held.axis_in_tcp or self.held_axis_in_tcp)
            axis /= np.linalg.norm(axis)
            center = rotation[-1] @ held.offset_in_tcp + transforms[-1, :3, 3]
            a[-1], b[-1] = center - axis * held.half_length, center + axis * held.half_length
            if lift is not None and not lift.observe(center, axis):
                pair = ("held_object", self.static_obstacles[lift.supports[0]].name)
                return SafetyCheckResult(False, "held_object_collision", 0., pair,
                                         reason="lift-off must remain upright, vertical and rising")
        best, pair, kind = math.inf, ("", ""), "safe"
        if left.size:
            gap = segment_segment_distance(a[left], b[left], a[right], b[right])
            gap -= radius[left] + radius[right]
            if not np.isfinite(gap).all():
                raise ValueError("invalid link distance")
            if cylinder:
                # The enclosing capsule gives a lower bound, not a verdict.
                # Only compare it with fully resolved (robot-only) pairs.
                cutoff = np.min(gap[:self._pairs.shape[1]], initial=math.inf)
                for k in np.flatnonzero((left == len(self._names)) & (gap <= cutoff + 1e-10)):
                    j = right[k]
                    offset = (a[j] + b[j]) * .5 - center
                    edge = (b[j] - a[j]) * .5
                    gap[k] = _cylinder_distance(axis, held.half_length, held.radius,
                                                offset, edge[None]) - radius[j]
            k = np.argmin(gap)
            best, i, j = float(gap[k]), left[k], right[k]
            pair = (names[i], names[j])
            kind = "held_object_collision" if i == len(self._names) else "self_collision"

        speed, force = 1.0, None
        scene = self._scene
        objects, labels, centers, half, rotations, outer, margins = scene
        if labels:
            # World AABBs lower-bound distance. Cull only when a box cannot
            # improve the exact minimum or affect fingertip slowdown.
            span = np.abs(a - b) * 0.5
            mid = (a + b) * .5
            # Axiswise 2-D arrays avoid materializing a links × boxes × 3 tensor.
            def lower_axis(k):
                return np.abs(mid[:, k, None] - centers[:, k]) - span[:, k, None] - outer[:, k]

            lower = np.maximum(np.maximum(lower_axis(0), lower_axis(1)), lower_axis(2))
            lower -= radius[:, None] + margins
            n = len(self.static_obstacles)
            if objects:
                lower[:, n:] -= _CONTACT_MARGIN_M
            cutoff = max(best, 0.05 if objects else 0.0)
            if retreat is not None:
                cutoff = max(cutoff, .0001)
            candidates = lower <= cutoff + 1e-10
            if held is not None and not cylinder:
                candidates[-1, n:] = False
            i, j = np.nonzero(candidates)
            if retreat is not None and (not len(i) or held is not None):
                retreat.active = {}
            if len(i):
                gap = segment_box_distance(a[i], b[i], centers[j], half[j], rotations[j])
                gap -= radius[i] + margins[j]
                if not np.isfinite(gap).all():
                    raise ValueError("invalid obstacle distance")
                if retreat is not None and held is None:
                    retreat.apply(i, j, gap, margins, n)
                    if retreat.active:
                        speed = .35
                for k in np.flatnonzero(j >= n):
                    if i[k] < len(self._names) and self._tips[i[k]]:
                        if gap[k] <= 0.05:
                            obj = objects[j[k] - n]
                            speed = min(speed, float(obj.approach_speed_scale))
                            force = min(force or math.inf, obj.max_gripper_force)
                        gap[k] = math.inf
                    else:
                        gap[k] -= _CONTACT_MARGIN_M
                if cylinder:
                    cutoff = np.min(gap[i < len(self._names)], initial=best)
                    # R.T is only approximately inverse for rounded OBBs.
                    # ||R.T R-I|| <= 3e-6 by _rotation, so an actual distance
                    # d maps to at most (1+3e-6)d + 3e-6*||half|| in box space.
                    rows = np.flatnonzero(i == len(self._names))
                    for k in rows:
                        box = j[k]
                        margin = margins[box] if box < n else _CONTACT_MARGIN_M
                        slack = 3e-6 * (max(cutoff, 0.) + held.radius + margin + sum(half[box]))
                        if gap[k] > cutoff + slack + 1e-10:
                            continue
                        if lift is not None and not final and box in lift.supports:
                            margin = 0.
                        edges = rotations[box].T * half[box, :, None]
                        gap[k] = _cylinder_distance(axis, held.half_length, held.radius,
                                                    centers[box] - center, edges) - margin
                    if lift is not None and not lift.supports and cutoff > 1e-10:
                        lift.identify(axis, scene, rows, j, gap, n)
                k = np.argmin(gap)
                if gap[k] < best:
                    best, pair = float(gap[k]), (names[i[k]], labels[j[k]])
                    kind = ("held_object_collision" if i[k] == len(self._names)
                            else "external_collision")
        safe = best > 1e-10
        return SafetyCheckResult(safe, "safe" if safe else kind, best, pair,
                                 in_contactable_approach=force is not None,
                                 recommended_speed_scale=speed, max_gripper_force=force,
                                 reason="" if safe else f"{kind}: {pair[0]} vs {pair[1]} ({best:.6g} m)")

    def check_trajectory(self, q_waypoints, *, max_step_rad=0.05, holding=None):
        """Sample by L1 joint travel. violating_step is a zero-based sample index."""
        _number(max_step_rad)
        step = min(max_step_rad, 0.05)
        path = np.asarray(q_waypoints)
        if path.ndim != 2 or not path.size:
            raise ValueError("expected a nonempty matrix of waypoints")
        if len(path) > MAX_SAMPLES:
            raise ValueError("trajectory sampling budget exceeded")
        # Include one initial sample, then at least one per edge (even repeats).
        # Check the exact counts before integer conversion or any FK evaluation.
        with np.errstate(over="ignore", invalid="ignore"):
            path = _array(path, path.shape)
            travel = np.abs(np.diff(path, axis=0, prepend=path[:1])).sum(axis=1)
            counts = np.maximum(1, np.ceil(travel / step))
            budget = counts.sum()
        if not math.isfinite(budget) or budget > MAX_SAMPLES:
            raise ValueError("trajectory sampling budget exceeded")
        best = None
        count, speed, force = 0, 1.0, None
        held = self.held_object if holding is None or holding is True else holding
        lift = None
        if len(path) > 1 and isinstance(held, HeldObjectSpec) and held.shape == "cylinder":
            lift = _LiftOff(held)
        retreat = None
        if len(path) > 1 and holding is None and held is None and self.static_obstacles:
            retreat = _BufferRetreat()
        start = path[0]
        for end, steps in zip(path, counts.astype(int).tolist()):
            for k in range(1, steps + 1):
                q = end if k == steps else start + (end - start) * (k / steps)
                if retreat is not None and count + 1 < budget:
                    result = self._check_pose(q, holding, retreat=retreat)
                    if not retreat.active:
                        retreat = None
                elif lift is None:
                    result = self.check_pose(q, holding=holding)
                else:
                    result = self._check_pose(q, held, lift, count + 1 == budget)
                    if not lift.supports:
                        lift = None  # No new support exemptions after sample zero.
                speed = min(speed, result.recommended_speed_scale)
                if not result.safe:
                    return replace(result, violating_step=count, recommended_speed_scale=speed)
                count += 1
                if best is None or result.min_clearance_m < best.min_clearance_m:
                    best = result
                if result.in_contactable_approach:
                    force = min(force or math.inf, result.max_gripper_force)
            start = end
        return replace(best, in_contactable_approach=force is not None,
                       recommended_speed_scale=speed, max_gripper_force=force)

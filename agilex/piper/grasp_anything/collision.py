"""Conservative interval checks on an idealised arm, tool and rigid payload."""

from dataclasses import dataclass

import numpy as np

from .kinematics import TCP, batch_fk, fk, tip

MARGIN = 1.0  # model clearance only, mm
# Upper bounds on downstream radius about each axis (including grasped object).
# The arm segments are 286, 252, 92 mm, tool <= 160 mm and payload <= 300 mm.
REACH = np.array([1150.0, 1150.0, 850.0, 600.0, 600.0, 550.0])
Z = np.array([0.0, 0.0, 1.0])


@dataclass
class Body:
    name: str
    center: np.ndarray
    # Half-edge vectors for a box, half-segment for a capsule, empty for sphere.
    spans: np.ndarray
    radius: float = 0.0
    axes: np.ndarray | None = None

    def support(self, axes):
        return np.abs(axes @ self.spans.swapaxes(-1, -2)).sum(axis=-1) + self.radius

    def bottom(self):
        return self.center[:, 2] - abs(self.spans[:, :, 2]).sum(axis=1) - self.radius


def box(name, center, rotation, half):
    axes = rotation.swapaxes(-1, -2)
    return Body(name, center, axes * np.array(half)[None, :, None], axes=axes)


def capsule(name, a, b, radius):
    return Body(name, (a + b) / 2, ((b - a) / 2)[:, None, :], radius)


def dot(a, b):
    return (a * b).sum(axis=-1, keepdims=True)


def nearest_delta(a, b):
    """Vector between closest points of the two finite link centre lines."""
    u, v = a.spans[:, 0] * 2, b.spans[:, 0] * 2
    w = a.center - b.center - (u - v) / 2
    aa, ab, bb, aw, bw = dot(u, u), dot(u, v), dot(v, v), dot(u, w), dot(v, w)
    det = aa * bb - ab * ab
    s = np.clip((ab * bw - bb * aw) / np.maximum(det, 1e-8), 0, 1)
    t = np.clip((ab * s + bw) / bb, 0, 1)
    s = np.clip((ab * t - aw) / aa, 0, 1)
    return w + s * u - t * v


def gap(a, b):
    """Projected separation is a lower bound. Inconclusive axes block a plan."""
    if a.radius and b.radius and a.spans.shape[1] and b.spans.shape[1]:
        return np.linalg.norm(nearest_delta(a, b), axis=1) - a.radius - b.radius
    delta = b.center - a.center
    unit = delta / np.maximum(np.linalg.norm(delta, axis=1, keepdims=True), 1e-8)
    axes = np.concatenate(
        [unit[:, None, :]]
        + [np.broadcast_to(v, (len(delta), 3, 3)) for v in (a.axes, b.axes) if v is not None],
        axis=1,
    )
    projected = np.abs((axes @ delta[:, :, None])[:, :, 0])
    return (projected - a.support(axes) - b.support(axes)).max(axis=1)


def robot(points, rotations, width):
    """Figure-eight link capsules, with a separate palm, fingers and pads."""
    links = [
        capsule(name, points[:, i], points[:, j], radius)
        for name, i, j, radius in (
            ("base", 0, 1, 58),
            ("upper", 1, 3, 53),
            ("forearm", 3, 4, 45),
            ("wrist", 4, 6, 36),
        )
    ]
    r, p = rotations[:, -1], points[:, -1]
    links.append(box("palm", p + r[:, :, 2] * 32, r, [42, 75, 32]))
    for sign, side in [(-1, "L"), (1, "R")]:
        axis = sign * r[:, :, 1]
        jaw = p + axis * width[:, None] / 2
        # Split the broad finger root from the tapered stem. Only the
        # terminal pad reaches the contact plane at +/- width / 2.
        links.append(box("knuckle_" + side, jaw + axis * 16 + r[:, :, 2] * 74, r, [31, 14, 18]))
        links.append(box("finger_" + side, jaw + axis * 11 + r[:, :, 2] * 101, r, [22, 9, 10]))
        links.append(box("pad_" + side, jaw + axis * 7 + r[:, :, 2] * 123, r, [16, 7, 14]))
    return links


def payload(scene, pose, points, rotations, held):
    center = np.broadcast_to(scene.center, (len(points), 3))
    if scene.shape == "cup":
        # A circumscribed square aligned with the closing axis encloses the cup.
        y = pose[:, 1]
        rotation = np.column_stack((np.cross(y, Z), y, Z))
    else:
        c, s = np.cos(scene.yaw), np.sin(scene.yaw)
        rotation = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    if held is not None:
        start, attitude = held
        relative = rotations[:, -1] @ attitude.T
        center = points[:, -1] + rotations[:, -1] @ TCP + relative @ (scene.center - start)
        rotation = relative @ rotation
    if scene.shape == "sphere":
        return Body("target", center, np.empty((1, 0, 3)), scene.size[0] / 2)
    return box("target", center, np.broadcast_to(rotation, (len(points), 3, 3)), scene.size / 2)


def _separations(scene, pose, states, phase, held):
    p, r = batch_fk(states[:, :6])
    parts = robot(p, r, states[:, 6])
    obj = payload(scene, pose, p, r, held)
    for i, body in enumerate(parts):
        if i:  # the base is bolted to the support
            yield body.name, "table", body.bottom() - scene.table_z
        # Ignore adjacent links and the assembled tool's internal connections.
        for other in parts[: min(max(i - 1, 0), 4)]:
            yield body.name, other.name, gap(body, other)
        if not (phase in ("close", "lift") and body.name.startswith("pad_")):
            yield body.name, obj.name, gap(body, obj)
    for i, bounds in enumerate(scene.obstacles):
        lo, hi = bounds[:3], bounds[3:]
        block = box(f"obstacle_{i}", ((lo + hi) / 2)[None], np.eye(3)[None], (hi - lo) / 2)
        for body in [*parts, obj]:
            yield body.name, block.name, gap(body, block)
    if phase == "lift":
        # The supported target starts at zero gap. Only the small IK/interpolation
        # tolerance is allowed below the support plane during breakaway.
        yield obj.name, "table", obj.bottom() - scene.table_z + MARGIN + 0.25


def check_path(scene, pose, states, phase):
    """Certify the linear joint/width intervals or refuse unresolved spans.

    At most sum(radius * |dq|/2) + |dw|/4 displacement from the midpoint
    per body. Check both moving bodies and bisect only uncertain intervals.
    """
    held = None
    if phase == "lift":
        frames = fk(states[0, :6])
        held = tip(*frames), frames[1][-1]
    left, right = states[:-1], states[1:]
    locations = np.arange(len(left), dtype=float)
    best = {"gap_mm": float("inf")}
    for level in range(15):
        mid = (left + right) / 2
        diff = np.abs(right - left)
        sweep = diff[:, :6] @ REACH + diff[:, 6] / 2
        pairs, gaps = [], []
        for a, b, values in _separations(scene, pose, mid, phase, held):
            pairs.append([a, b])
            gaps.append(values)
        gaps = np.array(gaps)
        closest = gaps.argmin(axis=0)
        minimum = gaps.min(axis=0)
        # Support contact is permitted, so exclude it from clearance reporting.
        report = gaps[:-1] if phase == "lift" else gaps
        row, col = np.unravel_index(report.argmin(), report.shape)
        if report[row, col] < best["gap_mm"]:
            best = {
                "pair": pairs[row],
                "phase": phase,
                "gap_mm": float(report[row, col]),
                "segment": float(locations[col] + 0.5 ** (level + 1)),
            }
        uncertain = minimum - sweep <= MARGIN
        if not uncertain.any():
            return True, best
        failed = minimum <= MARGIN
        if failed.any() or level == 14:
            # Show an early failing witness, not the deepest penetration.
            indices = np.flatnonzero(failed if failed.any() else uncertain)
            i = indices[locations[indices].argmin()]
            return False, {
                "pair": pairs[closest[i]],
                "phase": phase,
                "segment": float(locations[i] + 0.5 ** (level + 1)),
                "reason": "CLEARANCE" if minimum[i] <= MARGIN else "UNVERIFIED",
            }
        l, m, h = left[uncertain], mid[uncertain], right[uncertain]
        loc = locations[uncertain]
        left, right = np.vstack((l, m)), np.vstack((m, h))
        locations = np.r_[loc, loc + 0.5 ** (level + 1)]
    raise AssertionError("unreachable")

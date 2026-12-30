"""G1_23 self-clearance for planning and measured-state checks.

Adapted from 4paradigm/phanthymotus 2bab1af, motion_core/collision.py
(Apache-2.0). The fixed-hand profile uses only the shapes below. Mesh
links are approximated by joint segments, not exact mesh surfaces.
"""

import xml.etree.ElementTree as ET

import numpy as np


def _xyz(element):
    if element is None:
        return np.zeros(3)
    return np.array(element.get("xyz", "0 0 0").split(), dtype=float)


def _capsules(root, offsets):
    # The only primitives on the G1_23 are the feet and shoulder sockets.
    links = {link.attrib["name"]: link for link in root.findall("link")}
    covered = set()
    for name, link in links.items():
        for part in link.findall("collision"):
            (shape,) = part.find("geometry")
            if shape.tag == "mesh":
                continue
            origin = part.find("origin")
            center = _xyz(origin)
            radius = float(shape.attrib["radius"])
            covered.add(name)
            if shape.tag == "sphere":
                yield name, center, center, radius
            elif shape.tag == "cylinder" and name.endswith("_shoulder_pitch_link"):
                yield name, center, center, float(shape.attrib["length"]) / 2
            elif shape.tag == "cylinder" and name.endswith("_shoulder_roll_link"):
                # The short roll socket is represented by four edge capsules.
                if any(float(a) for a in origin.attrib["rpy"].split()):
                    raise ValueError("unexpected G1 shoulder socket orientation")
                r = float(shape.attrib["length"]) / 2
                corners = center + (radius - r) / np.sqrt(2) * np.array(
                    [[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]])
                for a, b in zip(corners, np.roll(corners, -1, axis=0)):
                    yield name, a, b, r
            else:
                raise ValueError(f"unexpected G1 collision shape on {name}")

    for name in sorted(links.keys() - covered):
        mass = links[name].find("inertial/mass")
        kg = float(mass.attrib["value"]) if mass is not None else 0.
        segments = False
        for offset in offsets.get(name, ()):
            length = np.linalg.norm(offset)
            if length < .02:
                continue
            radius = np.clip(.35 * length, .02, .06 if kg >= 3 else .045)
            inset = offset * min(radius / length, .3)
            yield name, inset, offset - inset, radius
            segments = True
        if not segments and (kg > .05 or name.endswith("_wrist_roll_rubber_hand_center")):
            yield name, np.zeros(3), np.zeros(3), .025


def _dot(a, b):
    return np.einsum("ij,ij->i", a, b)


def _closest(a, b, c, d):
    """Closest points on batches of segments, including zero-length spheres."""
    u, v, w = b - a, d - c, a - c
    uu, uv, vv = _dot(u, u), _dot(u, v), _dot(v, v)
    uw, vw = _dot(u, w), _dot(v, w)

    def fraction(num, den):
        return np.divide(num, den, out=np.zeros_like(num), where=den > 1e-12).clip(0, 1)

    # Project the infinite-line solution onto both segments. If the second
    # projection reaches an end, the first parameter must be recomputed.
    s = fraction(uv * vw - vv * uw, uu * vv - uv * uv)
    t = fraction(uv * s + vw, vv)
    s = fraction(uv * t - uw, uu)
    return a + s[:, None] * u, c + t[:, None] * v


class ArmClearance:
    def __init__(self, xml):
        root = ET.fromstring(xml)
        parents, fixed, offsets = {}, {}, {}
        for joint in root.findall("joint"):
            parent = joint.find("parent").attrib["link"]
            child = joint.find("child").attrib["link"]
            parents[child] = parent
            if joint.attrib["type"] == "fixed":
                fixed[child] = parent
            offsets.setdefault(parent, []).append(_xyz(joint.find("origin")))

        def rigid_body(link):
            while link in fixed:
                link = fixed[link]
            return link

        names, a, b, radii = zip(*_capsules(root, offsets))
        self.links = list(dict.fromkeys(names))
        self._indices = [self.links.index(n) for n in names]
        self._local = np.stack([a, b], axis=1)
        self._radii = np.array(radii)
        if not np.isfinite(self._local).all() or not np.isfinite(self._radii).all() or np.any(self._radii <= 0):
            raise ValueError("invalid G1 collision geometry")
        # Ignore only the same rigid body and its direct neighbours. In
        # particular, contact at the initial pose never removes a check.
        bodies = [rigid_body(n) for n in names]
        parent = {child: rigid_body(p) for child, p in parents.items()}
        self.pairs = [(i, j) for i, x in enumerate(bodies) for j, y in enumerate(bodies)
                      if i < j and x != y and parent.get(x) != y and parent.get(y) != x]
        if (len(names), len(self.pairs)) != (51, 1076):
            raise ValueError("unexpected G1_23 fixed-hand collision model")
        self._i, self._j = np.array(self.pairs).T
        self._sum = self._radii[self._i] + self._radii[self._j]

    def evaluate(self, transforms, *, near=False):
        """Return minimum surface gap in metres and optional near-axis witnesses."""
        if transforms.shape != (len(self.links), 4, 4) or not np.isfinite(transforms).all():
            raise ValueError("invalid G1 collision transforms")
        tf = transforms[self._indices]
        segments = self._local @ tf[:, :3, :3].transpose(0, 2, 1) + tf[:, None, :3, 3]
        a, b = segments[:, 0], segments[:, 1]
        # A pair's midpoint gap bounds its minimum from above. Subtracting
        # both half-lengths bounds it from below, so pruning is conservative.
        centers = (a + b) * .5
        half = np.linalg.norm(b - a, axis=1) * .5
        delta = centers[self._j] - centers[self._i]
        upper = np.sqrt(_dot(delta, delta)) - self._sum
        lower = upper - half[self._i] - half[self._j]
        limit = max(upper.min(), .08) if near else upper.min()
        keep = lower <= limit + 1e-12
        i, j = self._i[keep], self._j[keep]
        p, q = _closest(a[i], b[i], a[j], b[j])
        length = np.linalg.norm(q - p, axis=1)
        gaps = length - self._sum[keep]
        if not np.isfinite(gaps).all():
            raise ValueError("invalid G1 collision clearance")
        close = []
        if near:
            for k in np.flatnonzero(gaps < .08):
                normal = (q[k] - p[k]) / length[k] if length[k] > 1e-9 else np.array([0., 0., 1.])
                close.append((self.links[self._indices[i[k]]], self.links[self._indices[j[k]]],
                              p[k], q[k], normal, float(gaps[k])))
        return float(gaps.min()), close

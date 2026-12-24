"""DACH_TRON2A kinematics in base_Link; SI units and native vendor order."""
import json
import math
import os
import stat
import xml.etree.ElementTree as ET
from pathlib import Path
from itertools import combinations

import numpy as np

from common.control.collision_guard import CapsuleSpec, CollisionGuard, ContactableObject, StaticObstacle
from skeleton import JOINT_NAMES, MODEL_PATH
from state import ARM_LOWER, ARM_UPPER, HEAD_RAD_LIMITS

# CAD matched against tron2_sim MuJoCo geoms; physical sh-tron2 site survey pending.
CALIBRATION_VERIFIED = False
DEFAULT_SCENE = Path(__file__).with_name("safety_scene.json")
SCENE_ROOTS = (Path("/config/tron2"), Path("/work"))
SIDES = (("L", "left"), ("R", "right"))
# Historical TRON2 handeye.json and robot_model.py at d6e31601. D405
# optical (+right, +down, +forward) -> TCP, no renderer axis flip.
TCP_DEPTH = .131
HALF_OPENING = .0425
T_TCP_FROM_COLOR = {
    "L": np.array([
        [-.01867445521602858, -.9430689408284891, -.33207263899185513, .10118416701225558],
        [-.9998163480932521, .016184066836725724, .010263823171519871, .01262025037450529],
        [-.004305207063123804, .33220332452468776, -.943197973050668, .1116974805140112],
        [0, 0, 0, 1],
    ]),
    "R": np.array([
        [-.07551291, -.9623485, -.26111908, .10042839],
        [-.99641093, .08286922, -.01726103, .00611041],
        [.03824986, .25887848, -.96515226, .1096857],
        [0, 0, 0, 1],
    ]),
}


class DachFK:
    """Compile the DACH joint tree once, including fixed collision mounts."""

    def __init__(self):
        joints = ET.parse(MODEL_PATH).findall("joint")
        lookup = {name: i for i, name in enumerate(JOINT_NAMES)}
        self.lower = np.array((*ARM_LOWER, *(v[0] for v in HEAD_RAD_LIMITS)))
        self.upper = np.array((*ARM_UPPER, *(v[1] for v in HEAD_RAD_LIMITS)))
        # IK candidates must fit both exact URDF stops and rounded SDK bounds.
        self.ik_lower, self.ik_upper = self.lower.copy(), self.upper.copy()
        self.frames = []
        self.origin = np.tile(np.eye(4), (16, 1, 1))
        self.skew = np.zeros((16, 3, 3))
        # URDF traversal (yaw before pitch) differs from the SDK motor order.
        for j in joints:
            name = j.get("name")
            if name not in lookup and name not in (
                    "base_2_Joint", "base_3_Joint", "head_base_Joint", "grasper_L_Joint", "grasper_R_Joint"):
                continue
            origin = j.find("origin")
            if any(map(float, origin.get("rpy").split())):
                raise ValueError(f"Unexpected DACH joint rotation: {name}")
            transform = np.eye(4)
            transform[:3, 3] = origin.get("xyz").split()
            i = lookup.get(name)
            if i is not None:
                self.origin[i] = transform
                limits = j.find("limit")
                self.ik_lower[i] = max(self.lower[i], float(limits.get("lower")))
                self.ik_upper[i] = min(self.upper[i], float(limits.get("upper")))
                x, y, z = map(float, j.find("axis").get("xyz").split())
                self.skew[i] = [[0, -z, y], [z, 0, -x], [-y, x, 0]]
            self.frames.append((j.find("parent").get("link"), j.find("child").get("link"), i, transform))
        if not np.allclose(np.sum(self.skew**2, axis=(1, 2)), 2):
            raise ValueError("Missing or invalid DACH joint axes")
        self.square = self.skew @ self.skew

        for s, arm in SIDES:
            mount = f"grasper_{s}_Link"
            tcp = np.eye(4)
            tcp[2, 3] = -TCP_DEPTH
            self.frames.append((mount, arm + "_tcp", None, tcp))
            self.frames.append((arm + "_tcp", f"d405_{s}_Link", None, T_TCP_FROM_COLOR[s]))
            for jaw in "ab":
                self.frames.append((mount, f"finger_{s}_{jaw}_tip", None, np.eye(4)))

        # Cache constant transforms only. Every result must own fresh matrices.
        self._base = {"base_Link": np.eye(4)}
        self._moving = []
        for parent, child, i, fixed in self.frames:
            if i is None and parent in self._base:
                self._base[child] = self._base[parent] @ fixed
            else:
                # Identity jaw mounts only need a copy of the parent.
                if i is None and np.array_equal(fixed, np.eye(4)):
                    fixed = None
                self._moving.append((parent, child, i, fixed))

    def __call__(self, q):
        q = np.asarray(q, dtype=float)
        if q.shape != (16,) or not ((q >= self.lower) & (q <= self.upper)).all():
            raise ValueError("Expected 16 finite DACH positions within vendor limits")
        angles = q[:, None, None]
        local = self.origin.copy()
        local[:, :3, :3] += np.sin(angles) * self.skew + (1 - np.cos(angles)) * self.square
        world = {name: matrix.copy() for name, matrix in self._base.items()}
        for parent, child, i, fixed in self._moving:
            transform = fixed if i is None else local[i]
            world[child] = world[parent].copy() if transform is None else world[parent] @ transform
        return world


def _geometry(fk):
    """Use child joint offsets as segment endpoints in each parent frame."""
    offsets = {child: transform[:3, 3] for _, child, _, transform in fk.frames}
    body, column, neck, head = "base_Link", "base_2_Link", "head_yaw_Link", "head_pitch_Link"
    origin = (0., 0., 0.)
    capsules = [
        CapsuleSpec(body, (0, 0, -.040), (.025, 0, .172), .103),
        CapsuleSpec(column, origin, offsets["base_3_Link"], .060),
        CapsuleSpec(neck, origin, offsets[head], .061),
        CapsuleSpec(head, (0, -.082, 0), (0, .022, 0), .096),
    ]
    ignore = [(body, column), (body, neck), (body, head), (neck, head)]
    held_ignore = {}
    for s, arm in SIDES:
        pitch, roll, upper, elbow, forearm, bend, wrist, palm, camera = (
            f"{part}_{s}_Link" for part in ("proximal_pitch", "proximal_roll",
                "proximal_yaw", "elbow", "wrist_yaw", "wrist_pitch", "wrist_roll",
                "grasper", "d405"))
        tips = [f"finger_{s}_{jaw}_tip" for jaw in "ab"]
        chain = [pitch, roll, upper, elbow, forearm, bend, wrist, palm]
        for a, b, radius in zip(chain, chain[1:], (.058, .055, .052, .051, .045, .041, .041)):
            capsules.append(CapsuleSpec(a, origin, offsets[b], radius))
            ignore.append((a, b))
        # Color imager housing: enclose the 42x42x22 mm box extending
        # behind its optical center (-Z), including the mount to the palm.
        capsules.extend([
            CapsuleSpec(palm, origin, (0, 0, -.060), .038),
            CapsuleSpec(camera, (0, 0, -.001), (0, 0, -.023), .030),
            CapsuleSpec(palm, origin, T_TCP_FROM_COLOR[s][:3, 3] - (0, 0, TCP_DEPTH), .020),
        ])
        # No measured jaw opening in q16. Enclose the entire 85 mm stroke.
        # Proximal jaw roots remain non-contactable; only pads/tips exempt.
        for tip, sign in zip(tips, (1, -1)):
            y = sign * (HALF_OPENING + .012)
            capsules.append(CapsuleSpec(palm, (0, 0, -.094), (0, y, -.094), .012))
            for z in (-.126, -.164):
                capsules.append(CapsuleSpec(tip, (0, 0, z), (0, y, z), .017, True))
        # The shoulder socket, short elbow coupling and rigid wrist assembly
        # share material. Keep upper-arm vs wrist and all opposing links live.
        ignore.extend([(body, pitch), (body, roll), (column, pitch), (column, roll),
                       (upper, forearm), (forearm, wrist), (forearm, palm), (forearm, camera)])
        ignore.extend(combinations([bend, wrist, palm, camera, *tips], 2))
        held_ignore[arm] = [palm, *tips]
    return capsules, ignore, held_ignore


def _counter(center_xy, radius_m, z_m, angle_step_rad, segments, wall_radius_m,
             wall_z_m, wall_half_extents):
    """Enclose each historical scene_builder.py (d6e31601) wedge and front panel."""
    x, y = center_xy
    inner, outer = radius_m
    bottom, top = z_m
    step = angle_step_rad
    if (type(segments) is not int or not 1 <= segments <= 256 or not 0 < step < math.pi
            or not 0 < inner < outer or not bottom < top or not wall_radius_m > 0):
        raise ValueError("Invalid counter geometry")
    # Project an entire annular sector onto its radial and tangential axes.
    lo = inner * math.cos(step / 2)
    mid = (lo + outer) / 2
    half = ((outer - lo) / 2, outer * math.sin(step / 2), (top - bottom) / 2)
    for i in range(segments):
        theta = (i + .5 - segments / 2) * step
        c, s = math.cos(theta), math.sin(theta)
        rotation = ((c, -s, 0), (s, c, 0), (0, 0, 1))
        center = (x + mid * c, y + mid * s, (bottom + top) / 2)
        yield StaticObstacle(f"marble_overhang_{i}", center, half, rotation)
        wall = (x + wall_radius_m * c, y + wall_radius_m * s, wall_z_m)
        yield StaticObstacle(f"front_wall_{i}", wall, wall_half_extents, rotation)


def _configured_scene(value):
    """Resolve inside the original trusted root, then pin each directory while opening."""
    path = Path(value)
    root = next((base for base in SCENE_ROOTS if base in path.parents), None)
    if root is None or not path.is_absolute() or ".." in path.parts:
        raise ValueError("TRON2_SAFETY_SCENE must be under /config/tron2 or /work")
    try:
        resolved = path.resolve(strict=True)
        if root.resolve(strict=True) != root or root not in resolved.parents or not resolved.is_file():
            raise ValueError("Invalid TRON2_SAFETY_SCENE file or root")
        # Reopening the canonical path by name would permit a symlink swap.
        flags = os.O_RDONLY | os.O_NOFOLLOW
        directory = os.open(resolved.anchor, flags | os.O_DIRECTORY)
        try:
            for part in resolved.parts[1:-1]:
                parent = directory
                directory = os.open(part, flags | os.O_DIRECTORY, dir_fd=parent)
                os.close(parent)
            fd = os.open(resolved.name, flags | os.O_NONBLOCK, dir_fd=directory)
        finally:
            os.close(directory)
        with os.fdopen(fd, encoding="utf-8") as stream:
            if not stat.S_ISREG(os.fstat(fd).st_mode):
                raise ValueError("TRON2_SAFETY_SCENE must be a regular file")
            return json.load(stream)
    except (OSError, RuntimeError) as exc:
        raise ValueError("Cannot open TRON2_SAFETY_SCENE") from exc


def _load_scene(scene_path):
    """Explicit paths are trusted; re-evaluate the deployment override on every reload."""
    override = os.getenv("TRON2_SAFETY_SCENE") if scene_path is None else None
    if override:
        data = _configured_scene(override)
    else:
        path = DEFAULT_SCENE if scene_path is None else Path(scene_path)
        data = json.loads(path.read_text(encoding="utf-8"))
    try:
        if data["frame"] != "base_Link" or not data["static_obstacles"]:
            raise ValueError("Expected static obstacles in base_Link")
        if not isinstance(data.get("contactable", []), list):
            raise ValueError("Expected a list of contactable objects")
        static = [StaticObstacle(**item) for item in data["static_obstacles"]]
        if data.get("name") == "shanghai_frontdesk" or "counter" in data:
            static.extend(_counter(**data["counter"]))
        objects = [ContactableObject(**item) for item in data.get("contactable", [])]
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError("Invalid safety scene data") from exc
    if override and any(box.margin_m < .015 for box in static):
        raise ValueError("TRON2_SAFETY_SCENE requires static margins of at least 0.015 m")
    verified = bool(override) and data.get("calibration_verified") is True
    return static, objects, verified


def load_scene(scene_path=None):
    """Return the scene geometry without its deployment attestation."""
    static, objects, _ = _load_scene(scene_path)
    return static, objects


def build_guard(scene_path=None):
    fk = DachFK()
    capsules, ignore, held_ignore = _geometry(fk)
    static, objects, verified = _load_scene(scene_path)
    # A side-grasped bottle points along TCP +X, not tool approach (-Z).
    guard = CollisionGuard(capsules, fk, ignore, static, objects,
                           held_ignore_links=held_ignore, held_axis_in_tcp=(1, 0, 0))
    guard.calibration_verified = verified
    return guard

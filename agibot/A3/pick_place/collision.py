"""Sampled sphere-proxy checks, not mesh or continuous collision certification."""
import math
from copy import deepcopy
import numpy as np

from .model import interpolate_joint_state


def vec(value, n):
    a = np.asarray(value, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all():
        raise ValueError("invalid collision geometry vector")
    return a


PHASES = ("approach", "grasp", "lift", "transfer", "place", "retreat")


def motion_segments(finite_table):
    base = tuple((phase, phase) for phase in PHASES)
    if finite_table:
        return (("approach", "table_entry"), *base, ("retreat", "table_exit"))
    return base


def box_bounds(box):
    lo, hi = vec(box["min_m"], 3), vec(box["max_m"], 3)
    if np.any(lo >= hi):
        raise ValueError("invalid obstacle box")
    return lo, hi


class ProxyCollision:
    def __init__(self, model, scene):
        self.model = model
        self.scene = deepcopy(scene)
        scene = self.scene
        self.spheres = scene["spheres"]
        if not isinstance(self.spheres, list) or not 1 <= len(self.spheres) <= 100:
            raise ValueError("explicit link sphere proxies required")
        self.ids = {}
        for s in self.spheres:
            if s["id"] in self.ids or s["link"] not in model.links:
                raise ValueError("duplicate sphere or unknown A3 link")
            vec(s["center_m"], 3)
            if isinstance(s["radius_m"], bool) or not math.isfinite(s["radius_m"]) or s["radius_m"] <= 0:
                raise ValueError("invalid sphere radius")
            self.ids[s["id"]] = s
        self.pairs = scene["self_pairs"]
        if any(len(p) != 2 or p[0] == p[1] or any(i not in self.ids for i in p) for p in self.pairs):
            raise ValueError("invalid explicit self-collision pair")
        if ("table_plane" in scene) == ("table_box" in scene):
            raise ValueError("configure exactly one of table_plane or table_box")
        self.table = None
        self.plane = None
        if "table_box" in scene:
            self.table = box_bounds(scene["table_box"])
            clearance = scene["table_clearance_m"]
            if (isinstance(clearance, bool) or not isinstance(clearance, (int, float))
                    or not math.isfinite(clearance) or clearance <= 0):
                raise ValueError("positive table_clearance_m required with table_box")
            self.clearance = float(clearance)
        else:
            self.plane = vec(scene["table_plane"], 4)
            length = np.linalg.norm(self.plane[:3])
            if length < 1e-9:
                raise ValueError("invalid plane normal")
            self.plane /= length
        self.segments = motion_segments(self.table is not None)
        self.boxes = [(box["id"], *box_bounds(box)) for box in scene.get("boxes", [])]
        self.margin = float(scene["margin_m"])
        if not math.isfinite(self.margin) or self.margin < 0:
            raise ValueError("invalid collision margin")

    def check(self, q, *, stay_in_front=False):
        poses, _ = self.model.forward(q)
        centers = {i: (poses[s["link"]] @ np.r_[vec(s["center_m"], 3), 1])[:3] for i, s in self.ids.items()}
        hits = []
        for a, b in self.pairs:
            distance = np.linalg.norm(centers[a] - centers[b])
            if distance <= self.ids[a]["radius_m"] + self.ids[b]["radius_m"] + self.margin:
                hits.append({"kind": "self", "pair": [a, b]})
        for i, center in centers.items():
            radius = self.ids[i]["radius_m"] + self.margin
            if self.table is not None:
                lo, hi = self.table
                if np.linalg.norm(center - np.clip(center, lo, hi)) <= radius:
                    hits.append({"kind": "table", "sphere": i})
                if stay_in_front and center[0] + radius >= lo[0]:
                    hits.append({"kind": "table_entry_boundary", "sphere": i})
            elif np.dot(self.plane[:3], center) + self.plane[3] <= radius:
                hits.append({"kind": "table", "sphere": i})
            for box_id, lo, hi in self.boxes:
                if np.linalg.norm(center - np.clip(center, lo, hi)) <= radius:
                    hits.append({"kind": "obstacle", "sphere": i, "box": box_id})
        return hits

    def path(self, start, end, *, max_step_rad=.03, stay_in_front=False):
        self.model.validate(start)
        self.model.validate(end)
        if not 0 < max_step_rad <= .05:
            raise ValueError("joint sampling step must be in (0,0.05] rad")
        count = max(1, math.ceil(max(abs(end[n] - start[n]) for n in start) / max_step_rad))
        if count > 1000:
            raise ValueError("path requires too many samples")
        for index in range(count + 1):
            t = index / count
            q = interpolate_joint_state(start, end, t)
            hits = self.check(q, stay_in_front=stay_in_front)
            if hits:
                return {"clear": False, "sample_index": index, "samples": count + 1, "hits": hits,
                        "scope": "sampled_sphere_proxies", "mesh_checked": False}
        return {"clear": True, "samples": count + 1, "hits": [], "scope": "sampled_sphere_proxies",
                "mesh_checked": False, "continuous_collision_checked": False,
                "proxy_links": sorted({s["link"] for s in self.spheres}), "self_pairs_checked": len(self.pairs)}


def check_plan(plan, q, scene, *, side, backend, root_frame, tip_link):
    from .model import A3Model
    model = A3Model(side)
    if root_frame != model.root or tip_link != model.tip:
        raise ValueError("plan frame and tool frame must explicitly match A3 URDF root and palm")
    checker = ProxyCollision(model, scene)
    x, y, z, w = plan["orientation_xyzw"]
    orientation = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    previous = dict(q)
    results = []
    staging = None
    if checker.table is not None:
        initial_hits = checker.check(q, stay_in_front=True)
        if initial_hits:
            return {"checks_passed": False, "phase": "approach", "waypoint": "table_entry",
                    "hits": initial_hits, "results": results, "motion_ready": False}
        staging = model.forward(q)[0][model.tip].copy()
        staging[2, 3] = max(staging[2, 3], checker.table[1][2] + checker.clearance)
    for phase, waypoint in checker.segments:
        if waypoint in ("table_entry", "table_exit"):
            pose = staging.copy()
        else:
            pose = np.eye(4)
            pose[:3, :3], pose[:3, 3] = orientation, plan["waypoints_m"][waypoint]
        ik = model.solve(pose, previous, backend=backend)
        if not ik["converged"]:
            return {"checks_passed": False, "phase": phase, "waypoint": waypoint,
                    "ik": ik, "results": results, "motion_ready": False}
        collision = checker.path(previous, ik["joint_state"], stay_in_front=waypoint == "table_entry")
        results.append({"phase": phase, "waypoint": waypoint, "target_pose": pose.tolist(),
                        "ik": ik, "collision": collision})
        if not collision["clear"]:
            return {"checks_passed": False, "phase": phase, "waypoint": waypoint,
                    "results": results, "motion_ready": False}
        previous = ik["joint_state"]
    return {"checks_passed": True, "results": results, "motion_ready": False,
            "verification_level": "offline_ik_and_sampled_proxy_checks_only",
            "unchecked": ["proxy_physical_coverage", "mesh_geometry", "continuous_collision", "finger_contact", "physical_execution"]}

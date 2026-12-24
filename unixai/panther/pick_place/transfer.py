"""Plan and run one pick and place with a Panther arm, from the side or from above.

Everything is planned before the first command: table, object size and
closing direction from the saved depth, both placements, and every joint
waypoint. An unreachable or unsafe request is rejected with no motion.

Sequence (all poses in ``body_link``):

1. Move to the configured ready pose (joint space). The hand hangs low at the
   vendor rest pose and its fingers hit the base if opened there.
2. Open to the object width plus a margin.
3. ``grasp_mode=side`` (default): move above a stand-off point in front of the
   object with the fingers level and pointing away from the robot (joint
   space), go straight down, then straight forward until the fingertips are
   just past the object's centre at half its height. When every level approach
   would put the wrist or forearm into something, the hand points down at a
   slant instead, which raises the wrist.
   ``grasp_mode=top``: move above the object (joint space), descend straight.
4. Close to a command a few millimetres narrower than the object, and check
   where the fingers stopped.
5. Lift straight up, move across at the approach height (optional yaw turn),
   descend straight onto the placement, open; a side grasp then backs straight
   out before lifting, a top grasp lifts straight up.
6. Return to the ready pose and close the empty gripper.

Panther's shoulders sit only about 0.4 m above a desk, so a vertical hand
reaches little of it; a level hand reaches most of the desk in front.
"""

from __future__ import annotations

import math
import time

import numpy as np
from spatial_inputs import body_drift

from .geometry import decode_depth, intrinsics_matrix, pixel, transform
from .gripper import CLOSED_POSITION, GripperCurve, feedback_effort, feedback_position, touching
from .kinematics import IKError, axis_rotation, side_rotation, straight_path, timed, top_down_rotation
from .scene import (SceneError, check_place_area, check_raised_area, estimate_object, finger_obstacles, ghosts_behind,
                    image_directions, in_cylinders, raised_surface, surroundings, swept_obstacles, table_point,
                    table_scene)

# Right-arm postures that reach top grasps in front of Panther (from the
# bundled URDF). The left arm uses their mirror image.
TOP_GRASP_SEEDS_DEG = ((48, -92, -1, -157, -126, 47, 8, 39),
                       (32, -92, -1, -149, -119, 65, 9, 39),
                       (30, -78, -44, 147, -127, 111, 37, -39))
# Right-arm postures with the fingers level and pointing forward, 5 cm over a desk
# 0.37 m below body_link (found by random restarts over the bundled and the
# vendor's current wrist limits).
SIDE_GRASP_SEEDS_DEG = ((19, -8, -1, 1, -77, -5, -36, -6),
                        (31, -19, -5, -19, -63, -2, -24, -9),
                        (34, 5, -5, -10, -89, -10, -39, -6),
                        (57, -58, -3, -126, -82, 78, 30, -39),
                        (32, -12, -4, -13, -37, -25, -25, -46))
MIRROR_SIGNS = (-1.0, 1.0, -1.0, -1.0, 1.0, -1.0, -1.0, 1.0)
# Finger thickness along the closing axis and width across it (metres).
DEFAULT_FINGER_M = (0.015, 0.030)
# Fingertip to where the finger meets the gripper body: how deep a side grasp can reach.
DEFAULT_FINGER_LENGTH_M = 0.040
GRASP_MODES = ("side", "top")
# Side grasp: approach turns from the shoulder direction (deg), fingertips past the object's
# centre, stand-off before pushing in, palm length behind the fingers, finger edge above the
# table, finger edge below the object's top, clearance ahead of the fingertips (metres).
SIDE_TURNS_DEG = (0, -20, 20, -40, 40)
# Level first; the fingers slant down only when no level approach is clear and reachable (deg).
SIDE_PITCHES_DEG = (0, 10, 20, 35)
SIDE_PAST_CENTRE_M = 0.030
SIDE_STANDOFF_M = 0.03
SIDE_PALM_M = 0.03
SIDE_TABLE_CLEARANCE_M = 0.008
SIDE_TOP_MARGIN_M = 0.005
SIDE_CLEARANCE_M = 0.004
# Round envelopes between consecutive joint origins, elbow to wrist, and of the hand between the
# wrist and the finger roots, covering 97 to 99 % of the depth points seen on the right arm on 2026-12-24
# (the vendor's meshes are up to 15 mm slimmer); half the hand's height with the fingers level (metres).
ARM_LINKS_M = ((3, 4, 0.060), (4, 5, 0.060), (5, 6, 0.048))
HAND_RADIUS_M = 0.044
PALM_HALF_M = 0.035
# Kept between these envelopes and everything seen in the photograph.
ARM_CLEARANCE_M = 0.010
# Carrying: how far a held object may lean from how it stood, and its lowest edge above the table
# in joint-space moves. Estimates; the lean is what keeps papers in an open box.
CARRY_LEAN_MAX_RAD = math.radians(40)
CARRY_TABLE_CLEARANCE_M = 0.010


class TransferRejected(ValueError):
    """Rejected during planning; nothing has moved."""


class ArmBlocked(ValueError):
    """The arm would hit something standing ``height_m`` above the table."""
    def __init__(self, height_m):
        super().__init__(height_m)
        self.height_m = height_m


def blocked_message(blocked):
    """What the tallest of the ``(height, what, where)`` obstacles is and how to get past it."""
    height, what, where = max(blocked)
    thing = f"something {height * 1000:.0f} mm high" if height > 0.012 else "the table"
    return f"{what} would hit {thing}{where}; move it away or choose another spot"


def joints_from_text(text, names):
    values = [float(part.strip()) for part in str(text).split(",")]
    if len(values) != len(names) or not all(math.isfinite(v) for v in values):
        raise ValueError(f"expected {len(names)} comma-separated joint angles in degrees")
    return np.radians(values)


class BodyStateUnavailable(RuntimeError):
    """Fresh lift or base odometry is missing, so later body motion could not be detected."""
    code = "BODY_STATE_UNAVAILABLE"


def require_body_state(lift, odom):
    """A photograph is only usable if base and lift motion after it can be detected."""
    missing = [name for name, value in (("lift", lift), ("base odometry", odom)) if value is None]
    if missing:
        raise BodyStateUnavailable(f"Fresh {' and '.join(missing)} feedback is required to detect body "
                                   "motion after the photograph; no photograph was taken")


def check_unchanged(observation, lift, odom):
    """The table was located relative to the body: base or lift motion voids it."""
    metadata = observation["metadata"]
    before = metadata.get("lift_position_m")
    reference = metadata.get("odom_pose")
    if before is None or reference is None:
        raise TransferRejected("The photograph has no lift or base odometry reference; run observe again")
    if lift is None:
        raise TransferRejected("Lift feedback is unavailable; run observe again")
    if odom is None or odom["frame_id"] != reference["frame_id"]:
        raise TransferRejected("Base odometry is unavailable; run observe again")
    moved = body_drift(before, reference, lift, odom)
    if moved is not None:
        raise TransferRejected(f"The {moved} moved after the photograph; run observe again")


def grasp_seeds(side, ready_q, seeds_deg=TOP_GRASP_SEEDS_DEG):
    signs = np.ones(8) if side == "right" else np.asarray(MIRROR_SIGNS)
    return [np.asarray(ready_q, dtype=float)] + [np.radians(seed) * signs for seed in seeds_deg]


def turned(vector, normal, angle):
    """``vector`` turned by ``angle`` (rad) about the table normal, counter-clockwise from above."""
    return axis_rotation(normal, angle) @ np.asarray(vector, dtype=float)


def check_clear_joint_move(chain, start, end, scene, *, min_height_m=0.03, samples=20):
    """A joint-space move must keep the fingertips above the table.

    The controller interpolates joint angles, so the tool can dip between two
    raised poses; this samples the interpolation and rejects a dip.
    """
    for q in joint_samples(start, end, samples)[:-1]:
        tip = chain.fk(q)[:3, 3]
        height = float((tip - scene["table_point"]) @ scene["table_normal"])
        if height < min_height_m:
            raise IKError(f"the joint move from the ready pose would bring the fingertips "
                          f"{height * 1000:.0f} mm from the table")


def arm_cylinders(chain, q, finger_length_m, finger_radius_m=None):
    """Forearm, wrist and hand at ``q`` as ``(start, end, radius)``; the fingers too when given a radius."""
    tip, _, origins = chain.frames(q)
    root = tip[:3, 3] + tip[:3, 2] * finger_length_m
    cylinders = [(origins[a], origins[b], radius) for a, b, radius in ARM_LINKS_M]
    cylinders.append((root, origins[ARM_LINKS_M[-1][1]], HAND_RADIUS_M))
    if finger_radius_m is not None:
        cylinders.append((tip[:3, 3], root, finger_radius_m))
    return cylinders


def check_arm_clear(chain, path, around, finger_length_m, *, finger_radius_m=None, held=None):
    """Raise ``ArmBlocked`` if the arm would touch the ``surroundings`` anywhere along ``path``.

    ``held`` is the grasped object: ``bottom`` and ``top`` centre in the tool frame, and ``radius``.
    """
    points, heights = around
    for q in path:
        cylinders = arm_cylinders(chain, q, finger_length_m, finger_radius_m)
        if held is not None:
            pose = chain.fk(q)
            cylinders.append(held_cylinder(pose, held))
        hit = in_cylinders(points, cylinders, ARM_CLEARANCE_M)
        if hit.sum() > 1:
            raise ArmBlocked(float(heights[hit].max()))


def held_cylinder(pose, held):
    """``held`` as a ``(bottom, top, radius)`` cylinder in ``body_link`` with the tool at ``pose``."""
    return (*(pose[:3, :3] @ end + pose[:3, 3] for end in (held["bottom"], held["top"])), held["radius"])


def check_carry(chain, path, held, normal, table=None):
    """The held object stays near upright, and clear of the whole table plane when ``table`` is given.

    The plane counts beyond what the photograph shows: the table may go on outside it.
    """
    for q in path:
        pose = chain.fk(q)
        bottom, top, radius = held_cylinder(pose, held)
        axis = (top - bottom) / np.linalg.norm(top - bottom)
        lean = math.acos(min(1.0, max(-1.0, float(axis @ normal))))
        if lean > CARRY_LEAN_MAX_RAD:
            raise IKError(f"carrying would lean the object {math.degrees(lean):.0f} deg")
        if table is not None:
            lowest = min(float((end - table) @ normal) for end in (bottom, top)) - radius * math.sin(lean)
            if lowest < CARRY_TABLE_CLEARANCE_M:
                raise IKError(f"the held object would pass {lowest * 1000:.0f} mm above the table")


def joint_samples(start, end, samples=20):
    """The poses the controller passes through between two joint vectors."""
    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    return [start + fraction * (end - start) for fraction in np.linspace(0.0, 1.0, samples + 1)[1:]]


def photograph(observation):
    """Depth image, intrinsics, camera pose and image size of a saved photograph."""
    metadata = observation["metadata"]
    size = metadata["width"], metadata["height"]
    return (decode_depth(observation["depth_zlib"], *size), intrinsics_matrix(metadata["intrinsics"]["K"]),
            transform(metadata["camera_pose"]), size)


def placement(scene, depth, k, camera, place_pixel, radius, approach_m):
    """Where the object's base centre goes for a target pixel; raises ``SceneError`` if it may not.

    ``scene["place_height_m"]`` becomes how far above the table that is: 0, or
    the height of the level top the target pixel shows.
    """
    normal = scene["table_normal"]
    height = raised_surface(scene, depth, k, camera, place_pixel)
    centre = table_point(k, camera, place_pixel, scene["table_point"] + normal * height, normal)
    # The object crosses over with its base approach_height_mm above the table.
    if height > approach_m - 0.02:
        raise SceneError(f"The placement surface is {height * 1000:.0f} mm above the table; at most "
                         f"{(approach_m - 0.02) * 1000:.0f} mm is possible (approach_height_mm less 20 mm)")
    scene["place_height_m"] = height
    if height:
        check_raised_area(scene, depth, k, camera, centre, radius)
    else:
        check_place_area(scene, depth, k, camera, centre, radius + 0.015)
    return centre


def measure(observation, selected, displacement_mm, approach_m):
    """Object, table and placement centre from the saved photograph.

    The placement is ``None`` without a second position or a displacement (picking up only).
    """
    depth, k, camera, size = photograph(observation)
    pick_pixel = pixel(selected[0], *size)
    place_pixel = place_centre = None
    try:
        scene = estimate_object(depth, k, camera, pick_pixel)
        scene["place_height_m"] = 0.0
        radius = max(scene["width_m"], scene["length_m"]) / 2
        if displacement_mm is not None:
            right, down = image_directions(camera, scene["table_normal"])
            place_centre = scene["centre"] + (right * displacement_mm[0] + down * displacement_mm[1]) / 1000
            check_place_area(scene, depth, k, camera, place_centre, radius + 0.015)
        elif len(selected) > 1:
            place_pixel = pixel(selected[1], *size)
            place_centre = placement(scene, depth, k, camera, place_pixel, radius, approach_m)
    except SceneError as exc:
        raise TransferRejected(str(exc)) from None
    return scene, pick_pixel, place_pixel, place_centre


# A clear bottle measured 55 to 68 mm wide in photographs, and the fingers first
# pressed on its waist at about 52 mm (2026-12-23): more than the squeeze covers.
SEARCH_STEP_MM = 2
SEARCH_LIMIT_MM = 20


def widths(config, curve, width_mm):
    if width_mm < 3:
        raise TransferRejected("The selected object is too thin to grasp")
    if width_mm > curve.max_width - 10:
        raise TransferRejected(f"Object is {width_mm:.0f} mm wide; the gripper opens to {curve.max_width:.0f} mm")
    return min(curve.max_width, width_mm + config["open_margin_mm"]), max(0.0, width_mm - config["squeeze_mm"])


def search_positions(curve, close_width_mm):
    """Finger commands tried after the first close when nothing was touched, each 2 mm narrower."""
    return [curve.position(close_width_mm - extra)
            for extra in range(SEARCH_STEP_MM, SEARCH_LIMIT_MM + 1, SEARCH_STEP_MM) if close_width_mm - extra >= 0]


def segment_builder(config):
    speed = math.radians(config["joint_speed_deg_s"])
    linear = config["linear_speed_mm_s"] / 1000

    def segment(start, points, length=None):
        return {"waypoints": [list(map(float, p)) for p in points],
                "times": timed(points, start, max_joint_speed=speed, path_length=length,
                               linear_speed=linear if length is not None else None)}
    return segment


def solve_first(chain, pose, limits, seeds, ready_q):
    failure = None
    for seed in seeds:
        try:
            return chain.solve(pose, seed, limits, rest=ready_q)
        except IKError as exc:
            failure = exc
    raise failure


def plan(observation, config, chain, limits, current_q, ready_q, curve: GripperCurve, *,
         selected, displacement_mm=None, rotation_deg=0.0, side="right", fingers_m=DEFAULT_FINGER_M,
         finger_length_m=DEFAULT_FINGER_LENGTH_M, carry_q=None):
    """One transfer, or with ``carry_q`` a pick that ends holding the object in that pose."""
    mode = config["grasp_mode"]
    if mode not in GRASP_MODES:
        raise TransferRejected(f"grasp_mode must be one of {', '.join(GRASP_MODES)}")
    scene, pick_pixel, place_pixel, place_centre = measure(observation, selected, displacement_mm,
                                                          config["approach_height_mm"] / 1000)
    turn = -math.radians(rotation_deg)  # Positive request = clockwise from above.
    planner = plan_side if mode == "side" else plan_top
    options = {}
    if carry_q is not None:
        if mode != "side":
            raise TransferRejected("pick needs grasp_mode=side")
        options["carry_q"] = carry_q
    widest_hand = curve.max_width / 2000 + fingers_m[0]
    around = surroundings(scene, arm_cylinders(chain, current_q, finger_length_m, widest_hand))
    planned = planner(scene, place_centre, config, chain, limits, current_q, ready_q, curve,
                      turn=turn, side=side, fingers_m=fingers_m, finger_length_m=finger_length_m, around=around,
                      **options)
    planned.update({"grasp_mode": mode, "scene": scene, "pick_pixel": pick_pixel, "place_pixel": place_pixel,
                    "object_length_mm": scene["length_m"] * 1000, "object_height_mm": scene["height_m"] * 1000})
    return planned


def plan_top(scene, place_centre, config, chain, limits, current_q, ready_q, curve, *,
             turn, side, fingers_m, finger_length_m, around):
    width_mm = scene["width_m"] * 1000
    height_m = scene["height_m"]
    open_width, close_width = widths(config, curve, width_mm)
    if height_m < 0.015:
        raise TransferRejected("The selected object is too flat for a top grasp (under 15 mm)")
    normal = scene["table_normal"]
    grasp_above = max(0.010, height_m - config["grasp_depth_mm"] / 1000)
    pick = scene["centre"] + normal * grasp_above
    place = place_centre + normal * (grasp_above + config["place_release_height_mm"] / 1000)

    approach = config["approach_height_mm"] / 1000
    up = np.array([0.0, 0.0, approach])
    axes = [scene["closing_axis"], -scene["closing_axis"]]
    if scene["length_m"] < 1.15 * scene["width_m"]:
        # Nearly round: any closing direction fits; try more of them.
        for degrees in range(30, 180, 30):
            rotated = turned(scene["closing_axis"], np.array([0.0, 0.0, 1.0]), math.radians(degrees))
            axes += [rotated, -rotated]
    # Fingers descend open at the pick; at the placement they arrive closed and open there.
    pick_opening = (open_width / 1000, open_width / 1000)
    place_opening = (close_width / 1000, open_width / 1000)
    place_tip = scene["place_height_m"] + grasp_above + config["place_release_height_mm"] / 1000
    segment = segment_builder(config)
    failures, blocked = [], []
    for axis in axes:
        place_axis = turned(axis, np.array([0.0, 0.0, 1.0]), turn)
        obstacle = None
        for where, centre, closing, opening, tip in (
                ("beside the object", scene["centre"], axis, pick_opening, grasp_above),
                ("at the placement", place_centre, place_axis, place_opening, place_tip)):
            _, height = finger_obstacles(scene, centre, closing, opening, tip, fingers_m)
            if height is not None:
                obstacle = (height, "The open fingers", " " + where)
                break
        if obstacle is not None:
            blocked.append(obstacle)
            continue
        poses = {}
        for name, position, closing in (("pick", pick, axis), ("place", place, place_axis)):
            for suffix, offset in (("", 0), ("_above", 1)):
                pose = np.eye(4)
                pose[:3, :3] = top_down_rotation(closing)
                pose[:3, 3] = position + up * offset
                poses[name + suffix] = pose
        try:
            above = solve_first(chain, poses["pick_above"], limits, grasp_seeds(side, ready_q), ready_q)
            check_clear_joint_move(chain, ready_q, above, scene)
            descend = straight_path(chain, above, poses["pick_above"], poses["pick"], limits)
            transit = straight_path(chain, above, poses["pick_above"], poses["place_above"], limits,
                                    step_m=0.02)
            place_above = transit[-1]
            place_descend = straight_path(chain, place_above, poses["place_above"], poses["place"], limits)
            check_clear_joint_move(chain, place_above, ready_q, scene)
            check_arm_clear(chain, joint_samples(ready_q, above) + descend + transit + place_descend
                            + joint_samples(place_above, ready_q), around, finger_length_m)
        except IKError as exc:
            failures.append(str(exc))
            continue
        except ArmBlocked as exc:
            blocked.append((exc.height_m, "The wrist or forearm", ""))
            continue
        lift = list(reversed(descend[:-1])) + [above]
        place_lift = list(reversed(place_descend[:-1])) + [place_above]
        segments = {
            "to_ready": segment(current_q, [ready_q]),
            "to_pick": segment(ready_q, [above]),
            "pick_descend": segment(above, descend, approach),
            "pick_lift": segment(descend[-1], lift, approach),
            "move_to_place": segment(above, transit,
                                     float(np.linalg.norm(poses["place_above"][:3, 3] - poses["pick_above"][:3, 3]))),
            "place_descend": segment(place_above, place_descend, approach),
            "place_lift": segment(place_descend[-1], place_lift, approach),
            "return_ready": segment(place_above, [ready_q]),
        }
        return {
            "segments": segments, "pick_mm": (pick * 1000).tolist(), "place_mm": (place * 1000).tolist(),
            "object_width_mm": width_mm,
            "open_position": curve.position(open_width), "close_position": curve.position(close_width),
            "search_positions": search_positions(curve, close_width),
            "open_width_mm": open_width, "close_width_mm": close_width,
            "closing_axis": axis.tolist(), "place_closing_axis": place_axis.tolist(),
        }
    if not failures:
        raise TransferRejected(blocked_message(blocked))
    reason = "The arm cannot reach the object or placement with a vertical grasp: " + failures[0]
    if blocked:
        reason += " (other gripper directions would hit a neighbouring object)"
    raise TransferRejected(reason)


def side_directions(scene, shoulder):
    """Horizontal approach directions, preferred first.

    The hand comes from the arm's side of the object: straight from the
    shoulder, turned up to 40 degrees either way, or along the object's long
    side so the fingers close across its narrow width.
    """
    normal = scene["table_normal"]
    toward = scene["centre"] - shoulder
    toward = toward - normal * (toward @ normal)
    toward /= np.linalg.norm(toward)
    directions = [turned(toward, normal, math.radians(degrees)) for degrees in SIDE_TURNS_DEG]
    along = np.cross(normal, scene["closing_axis"])
    for candidate in (along, -along):
        if candidate @ toward > math.cos(math.radians(max(SIDE_TURNS_DEG))):
            directions.append(candidate / np.linalg.norm(candidate))
    return directions


def plan_side(scene, place_centre, config, chain, limits, current_q, ready_q, curve, *,
              turn, side, fingers_m, finger_length_m, around, carry_q=None):
    """Fingers pointing away from the robot, closing horizontally at half the object height.

    Sequence: above the stand-off point in front of the object (joint space),
    straight down, straight forward along the fingers until the tips are just
    past the object's centre, close, straight up; across at the approach
    height, straight down onto the placement, open, straight back out, up.
    The fingers are level if any such approach is clear and within reach.
    With ``carry_q`` the object goes from above the pick to the ready pose and
    on to that pose instead, and ``held`` in the plan says how it is held.
    """
    normal = scene["table_normal"]
    thickness, finger_width = fingers_m
    height_m = scene["height_m"]
    # Across the closing axis each finger is upright here: its lower edge keeps clear of the table.
    lowest = finger_width / 2 + SIDE_TABLE_CLEARANCE_M
    grasp_height = max(height_m / 2, lowest)
    if grasp_height > height_m - SIDE_TOP_MARGIN_M:
        raise TransferRejected(f"The selected object is {height_m * 1000:.0f} mm tall; a side grasp needs at least "
                               f"{(lowest + SIDE_TOP_MARGIN_M) * 1000:.0f} mm (grasp_mode=top grasps lower objects "
                               "from above)")
    release = config["place_release_height_mm"] / 1000
    approach = config["approach_height_mm"] / 1000
    up = normal * approach
    footprint = scene["outline"] - scene["centre"]
    footprint = footprint - np.outer(footprint @ normal, normal)
    shoulder = chain.frames(ready_q)[2][0]
    candidates = []
    for direction in side_directions(scene, shoulder):
        closing = np.cross(normal, direction)
        along, across = footprint @ direction, footprint @ closing
        candidates.append((round(float(np.ptp(across)) * 200), len(candidates), direction, closing, along, across))
    # Narrowest grip first. Among equal widths (a round object from any side, or the hand turned over,
    # its two fingers being alike) the quickest wins, which also spares the wrist a half turn.
    candidates.sort(key=lambda item: item[:2])
    segment = segment_builder(config)
    failures, blocked, unfit = [], [], []
    best = None
    object_radius = float(np.max(np.linalg.norm(footprint, axis=1)))
    options = [(math.radians(pitch), *candidate) for pitch in SIDE_PITCHES_DEG for candidate in candidates]
    for pitch, grip, _, direction, closing, along, across in options:
        if best is not None and (pitch, grip) != best[0]:
            break
        level, slope = math.cos(pitch), math.tan(pitch)
        width_mm = float(np.ptp(across)) * 1000
        try:
            open_width, close_width = widths(config, curve, width_mm)
        except TransferRejected as exc:
            unfit.append(str(exc))
            continue
        half_depth = float(np.ptp(along)) / 2
        # Fingertips just past the centre line, short of the far face, and the near face short of the palm.
        insert = min(SIDE_PAST_CENTRE_M, half_depth - 0.005,
                     finger_length_m * level - PALM_HALF_M * math.sin(pitch) - half_depth - 0.005)
        if insert < 0:
            unfit.append(f"the object is {half_depth * 2000:.0f} mm deep along the fingers, which are "
                         f"{finger_length_m * 1000:.0f} mm long")
            continue
        middle = (scene["centre"] + direction * (along.min() + along.max()) / 2
                  + closing * (across.min() + across.max()) / 2)
        standoff = (insert + half_depth + SIDE_STANDOFF_M) / level
        pick = middle + normal * grasp_height + direction * insert
        half_span = open_width / 2000 + thickness
        sweep = (-(standoff + finger_length_m + SIDE_PALM_M) * level, SIDE_CLEARANCE_M)
        forward = direction * level - normal * math.sin(pitch)
        front = pick - forward * standoff
        positions = {"front_above": front + up, "front": front, "pick": pick, "pick_above": pick + up}
        approaches = [("in front of the object", pick, direction, grasp_height)]
        if carry_q is None:
            place_direction = turned(direction, normal, turn)
            place_closing = np.cross(normal, place_direction)
            place = place_centre + normal * (grasp_height + release) + place_direction * insert
            place_forward = place_direction * level - normal * math.sin(pitch)
            place_back = place - place_forward * standoff
            positions.update({"place_above": place + up, "place": place, "place_back": place_back,
                              "place_back_above": place_back + up})
            approaches.append(("at the placement", place, place_direction,
                               scene["place_height_m"] + grasp_height + release))
        for roll in (closing, -closing):
            obstacle = None
            for where, tip, heading, floor in approaches:
                _, height = swept_obstacles(scene, tip, heading, sweep, half_span,
                                            floor - finger_width / 2 / level, rise=slope)
                if height is not None:
                    obstacle = (height, "The open fingers", " " + where)
                    break
            if obstacle is not None:
                blocked.append(obstacle)
                continue
            poses = {}
            for name, position in positions.items():
                pose = np.eye(4)
                at_place = name.startswith("place")
                pose[:3, :3] = side_rotation(place_forward if at_place else forward,
                                             turned(roll, normal, turn) if at_place else roll)
                pose[:3, 3] = position
                poses[name] = pose
            try:
                above = solve_first(chain, poses["front_above"], limits,
                                    grasp_seeds(side, ready_q, SIDE_GRASP_SEEDS_DEG), ready_q)
                check_clear_joint_move(chain, ready_q, above, scene)
                down = straight_path(chain, above, poses["front_above"], poses["front"], limits)
                push = straight_path(chain, down[-1], poses["front"], poses["pick"], limits)
                lift = straight_path(chain, push[-1], poses["pick"], poses["pick_above"], limits)
                bottom = scene["centre"] - normal * float((scene["centre"] - scene["table_point"]) @ normal)
                inverse = poses["pick"][:3, :3].T
                held = {"bottom": inverse @ (bottom - pick), "top": inverse @ (bottom + normal * height_m - pick),
                        "radius": object_radius}
                opened = joint_samples(ready_q, above)
                if carry_q is None:
                    transit = straight_path(chain, lift[-1], poses["pick_above"], poses["place_above"], limits,
                                            step_m=0.02)
                    place_down = straight_path(chain, transit[-1], poses["place_above"], poses["place"], limits)
                    back = straight_path(chain, place_down[-1], poses["place"], poses["place_back"], limits)
                    back_up = straight_path(chain, back[-1], poses["place_back"], poses["place_back_above"], limits)
                    check_clear_joint_move(chain, back_up[-1], ready_q, scene)
                    alone, loaded = down + push + lift + place_down + back + back_up, transit
                    opened = opened + joint_samples(back_up[-1], ready_q)
                else:
                    home, stow = joint_samples(lift[-1], ready_q), joint_samples(ready_q, carry_q)
                    check_carry(chain, home, held, normal, scene["table_point"])
                    check_carry(chain, stow, held, normal)
                    alone, loaded = down + push + lift, home + stow
                check_arm_clear(chain, alone, around, finger_length_m)
                check_arm_clear(chain, loaded, around, finger_length_m, held=held)
                check_arm_clear(chain, opened, around, finger_length_m, finger_radius_m=half_span)
            except IKError as exc:
                failures.append(str(exc))
                continue
            except ArmBlocked as exc:
                blocked.append((exc.height_m, "The wrist or forearm", ""))
                continue
            segments = {
                "to_ready": segment(current_q, [ready_q]),
                "to_pick": segment(ready_q, [above]),
                "pick_descend": segment(above, down + push, approach + standoff),
                "pick_lift": segment(push[-1], lift, approach),
            }
            if carry_q is None:
                segments.update({
                    "move_to_place": segment(lift[-1], transit,
                                             float(np.linalg.norm(positions["place_above"] - positions["pick_above"]))),
                    "place_descend": segment(transit[-1], place_down, approach),
                    "place_lift": segment(place_down[-1], back + back_up, standoff + approach),
                    "return_ready": segment(back_up[-1], [ready_q]),
                })
                ending = {"place_mm": (place * 1000).tolist(), "place_closing_axis": place_closing.tolist()}
            else:
                segments.update({"hold_ready": segment(lift[-1], [ready_q]), "carry": segment(ready_q, [carry_q])})
                ending = {"held": dict(held, standoff_m=standoff, open_width_mm=open_width)}
            duration = sum(item["times"][-1] for item in segments.values())
            if best is not None and duration >= best[1]:
                continue
            best = (pitch, grip), duration, {
                "segments": segments, "pick_mm": (pick * 1000).tolist(), **ending,
                "object_width_mm": width_mm,
                "open_position": curve.position(open_width), "close_position": curve.position(close_width),
                "search_positions": search_positions(curve, close_width),
                "open_width_mm": open_width, "close_width_mm": close_width,
                "closing_axis": closing.tolist(),
                "approach_axis": forward.tolist(), "approach_pitch_deg": math.degrees(pitch),
                "grasp_height_mm": grasp_height * 1000,
            }
    if best is not None:
        return best[2]
    if not failures and not blocked:
        raise TransferRejected("No side grasp fits the selected object: " + unfit[0])
    if not failures:
        raise TransferRejected(blocked_message(blocked))
    reason = "The arm cannot reach the object or placement with a side grasp: " + failures[0]
    if blocked:
        reason += f" (in other directions: {blocked_message(blocked)})"
    raise TransferRejected(reason)


def plan_place(observation, config, chain, limits, current_q, ready_q, curve, *,
               selected, held, side="right", fingers_m=DEFAULT_FINGER_M, finger_length_m=DEFAULT_FINGER_LENGTH_M):
    """Put down what a pick left in the gripper, at a pixel of a new photograph.

    ``held`` is the pick plan's: the object's bottom and top in the tool frame,
    so it lands upright whatever the body has done since. The hand keeps the slant
    it grasped with and leaves the way it came in: straight back, then up.
    """
    depth, k, camera, size = photograph(observation)
    place_pixel = pixel(selected[0], *size)
    approach = config["approach_height_mm"] / 1000
    release = config["place_release_height_mm"] / 1000
    thickness, finger_width = fingers_m
    bottom, standoff = np.asarray(held["bottom"]), held["standoff_m"]
    half_span = held["open_width_mm"] / 2000 + thickness
    own = arm_cylinders(chain, current_q, finger_length_m, curve.max_width / 2000 + thickness)
    own.append(held_cylinder(chain.fk(current_q), held))
    try:
        scene = table_scene(depth, k, camera, place_pixel)
        if in_cylinders(scene["centre"][None], own, 0.03)[0]:
            raise SceneError("The target point shows the arm or the held object, not a place to put it down")
        scene["object_mask"] = np.flatnonzero(in_cylinders(scene["points"], own, 0.03)
                                              | ghosts_behind(scene["points"], camera[:3, 3], own[-1]))
        place_centre = placement(scene, depth, k, camera, place_pixel, held["radius"], approach)
    except SceneError as exc:
        raise TransferRejected(str(exc)) from None
    normal, around = scene["table_normal"], surroundings(scene, own)
    # The tool frame's level finger direction and the object's upright axis, to line up with the table.
    upright = np.asarray(held["top"]) - bottom
    upright = upright / np.linalg.norm(upright)
    fingers = np.array([0.0, 0.0, -1.0])
    level = float(np.linalg.norm(fingers - upright * (fingers @ upright)))
    heading = (fingers - upright * (fingers @ upright)) / level
    in_tool = np.column_stack((heading, np.cross(upright, heading), upright))
    grasp_height = float(-bottom @ upright)
    from_shoulder = place_centre - chain.frames(ready_q)[2][0]
    from_shoulder = from_shoulder - normal * (from_shoulder @ normal)
    from_shoulder /= np.linalg.norm(from_shoulder)
    up = normal * approach
    segment = segment_builder(config)
    failures, blocked, best = [], [], None
    for turn in SIDE_TURNS_DEG:
        direction = turned(from_shoulder, normal, math.radians(turn))
        rotation = np.column_stack((direction, np.cross(normal, direction), normal)) @ in_tool.T
        place = place_centre + normal * release - rotation @ bottom
        back_off = place - rotation @ fingers * standoff
        _, height = swept_obstacles(
            scene, place, direction, (-(standoff + finger_length_m + SIDE_PALM_M) * level, SIDE_CLEARANCE_M),
            half_span, scene["place_height_m"] + grasp_height + release - finger_width / 2 / level,
            rise=max(0.0, -float(fingers @ upright)) / level)
        if height is not None:
            blocked.append((height, "The open fingers", " at the placement"))
            continue
        poses = []
        for position in (place + up, place, back_off, back_off + up):
            pose = np.eye(4)
            pose[:3, :3], pose[:3, 3] = rotation, position
            poses.append(pose)
        try:
            above = solve_first(chain, poses[0], limits, grasp_seeds(side, ready_q, SIDE_GRASP_SEEDS_DEG), ready_q)
            down = straight_path(chain, above, poses[0], poses[1], limits)
            back = straight_path(chain, down[-1], poses[1], poses[2], limits)
            back_up = straight_path(chain, back[-1], poses[2], poses[3], limits)
            check_clear_joint_move(chain, back_up[-1], ready_q, scene)
            stow, over = joint_samples(current_q, ready_q), joint_samples(ready_q, above)
            check_carry(chain, stow, held, normal)
            check_carry(chain, over, held, normal, scene["table_point"])
            check_arm_clear(chain, stow + over, around, finger_length_m, held=held)
            check_arm_clear(chain, down + back + back_up, around, finger_length_m)
            check_arm_clear(chain, joint_samples(back_up[-1], ready_q), around, finger_length_m,
                            finger_radius_m=half_span)
        except IKError as exc:
            failures.append(str(exc))
            continue
        except ArmBlocked as exc:
            blocked.append((exc.height_m, "The arm or the held object", ""))
            continue
        segments = {"to_ready": segment(current_q, [ready_q]), "move_to_place": segment(ready_q, [above]),
                    "place_descend": segment(above, down, approach),
                    "place_lift": segment(down[-1], back + back_up, standoff + approach),
                    "return_ready": segment(back_up[-1], [ready_q])}
        duration = sum(item["times"][-1] for item in segments.values())
        if best is None or duration < best[0]:
            best = duration, {"segments": segments, "place_mm": (place * 1000).tolist(), "place_pixel": place_pixel,
                              "place_height_mm": scene["place_height_m"] * 1000,
                              "open_position": curve.position(held["open_width_mm"])}
    if best is not None:
        return best[1]
    if not failures:
        raise TransferRejected(blocked_message(blocked))
    raise TransferRejected("The arm cannot put the held object down there: " + failures[0]
                           + (f" (in other directions: {blocked_message(blocked)})" if blocked else ""))


# Up to one second for the arm to come to rest after a trajectory.
SETTLE_POLLS, SETTLE_POLL_S = 20, 0.05
ARRIVED_RAD = math.radians(0.3)


class Transfer:
    """Runs a plan on a claimed arm. ``device`` is the Panther adapter."""

    def __init__(self, device, claim, side, plan_, cancel, stage, config):
        self.device, self.claim, self.side, self.plan = device, claim, side, plan_
        self.cancel, self.stage_callback, self.config = cancel, stage, config
        self.current_stage = "checking"
        self.last_completed_stage = None
        self.holding_object_possible = False
        self.release_completed = False
        self.grasp = None
        self.effort = None

    def stage(self, name):
        self.last_completed_stage = self.current_stage
        self.current_stage = name
        self.stage_callback(name)

    def progress(self):
        return {"stage": self.current_stage, "last_completed_stage": self.last_completed_stage,
                "holding_object_possible": self.holding_object_possible,
                "release_completed": self.release_completed, "grasp": self.grasp}

    def check_cancel(self):
        if self.cancel.is_set():
            raise RuntimeError("Action cancelled")

    def move(self, name):
        self.check_cancel()
        segment = self.plan["segments"][name]
        if name in ("to_ready", "carry") and self.offset(segment["waypoints"][-1]) < ARRIVED_RAD:
            return
        self.device.follow_arm_trajectory(self.claim, segment["waypoints"], segment["times"], self.cancel)
        # The controller reports success on time, with the arm still about 0.1 s behind
        # (1.6 deg at 15 deg/s on 2026-12-23): let it catch up before judging where it stopped.
        for _ in range(SETTLE_POLLS):
            error = self.offset(segment["waypoints"][-1])
            if error < ARRIVED_RAD:
                break
            self.cancel.wait(SETTLE_POLL_S)
            self.check_cancel()
        # Estimate, to be checked on the first low-speed run: 1.5 deg of joint
        # error is about 15 mm at the fingertips at full reach.
        if error > math.radians(1.5):
            raise RuntimeError(f"Arm stopped {math.degrees(error):.1f} deg from the {name} target")

    def offset(self, target):
        """Largest joint distance from ``target`` (rad)."""
        actual = self.device.joint_positions()
        return max(abs(actual[joint] - value) for joint, value in zip(self.claim_names(), target))

    def claim_names(self):
        return tuple(f"joint_{'la' if self.side == 'left' else 'ra'}{i}" for i in range(8))

    def gripper(self, position, *, settle_s):
        self.check_cancel()
        self.device.gripper({"action": "set", "side": self.side, "position": float(position)})
        # The vendor command has no completion; full travel takes about 0.4 s.
        self.cancel.wait(settle_s)
        stable, previous = 0, None
        for _ in range(30):
            self.check_cancel()
            state = self.device.gripper_state().get(self.side)
            value, self.effort = feedback_position(state), feedback_effort(state)
            if value is not None and previous is not None and abs(value - previous) < 0.003:
                stable += 1
                if stable >= 3:
                    return value
            else:
                stable = 0
            previous = value
            self.cancel.wait(0.1)
        return None  # no fresh, settled reading: the finger position is unverified

    def run(self):
        """Pick up, carry over and put down."""
        self.grasp_object()
        self.put_down()
        return self.result()

    def run_pick(self):
        """Pick up and stop in the carry pose, still holding."""
        self.grasp_object(must_hold=True)
        self.stage("hold_ready")
        self.move("hold_ready")
        self.stage("carry")
        self.move("carry")
        if still_held(self.device, self.side, self.grasp) is False:
            self.holding_object_possible = False
            raise ObjectLost("The object was no longer between the fingers in the carry pose; "
                             "it may have dropped on the way from the pick point.")
        self.last_completed_stage = self.current_stage
        return {**self.measured(), "pick_completed": True, "holding": True, **self.progress()}

    def run_place(self, grasp):
        """Put down what an earlier ``run_pick`` left in the gripper."""
        self.grasp, self.holding_object_possible = grasp, True
        self.stage("move_to_ready")
        self.move("to_ready")
        self.put_down()
        return {"ok": True, "place_pixel": self.plan["place_pixel"], "place_body_mm": self.plan["place_mm"],
                "place_surface_height_mm": round(self.plan["place_height_mm"], 1),
                "place_completed": True, "holding": False, **self.progress()}

    def grasp_object(self, *, must_hold=False):
        """Close on the object and lift it. ``must_hold``: a grasp that is not felt always counts as missed."""
        must_hold = must_hold or self.config["abort_on_missed_grasp"]
        self.stage("move_to_ready")
        self.move("to_ready")
        self.stage("pick_open")
        if self.gripper(self.plan["open_position"], settle_s=0.6) is None:
            # Nothing has been touched yet; without feedback the grasp could not be checked.
            raise GripperFeedbackUnavailable("No fresh, settled gripper feedback after opening; the grasp "
                                             "could not be verified, so the arm stopped at the ready pose.")
        self.stage("move_to_pick")
        self.move("to_pick")
        self.stage("pick_descend")
        self.move("pick_descend")
        self.stage("pick_close")
        self.holding_object_possible = True
        # Not for a soft object declared with abort_on_missed_grasp off: it would give way at every step.
        search = self.plan["search_positions"] if must_hold else []
        for index, command in enumerate([self.plan["close_position"], *search]):
            stopped = self.gripper(command, settle_s=0.2 if index else 0.6)
            method = None if stopped is None else touching(command, stopped, self.effort)
            if stopped is None or method:
                break
        detected = None if stopped is None else method is not None
        self.grasp = {"commanded_position": command, "stopped_position": stopped, "effort": self.effort,
                      "detected": detected, "method": method}
        if detected is None:
            # The object may or may not be held: put it back down where it stood, never carry it.
            self.stage("unverified_open")
            self.gripper(self.plan["open_position"], settle_s=0.6)
            self.stage("pick_lift")
            self.move("pick_lift")
            self.stage("returning")
            self.move_return_from_pick(close=False)
            raise GripperFeedbackUnavailable("Gripper feedback was lost while closing; the grasp could not be "
                                             "verified. The gripper was opened at the pick point and the arm "
                                             "returned to the ready pose without transferring.")
        if detected is False and must_hold:
            # Open where the object stands: a soft one that gave way like air is not dropped from the lift.
            self.stage("missed_open")
            self.gripper(self.plan["open_position"], settle_s=0.6)
            self.holding_object_possible = False
            self.stage("pick_lift")
            self.move("pick_lift")
            self.stage("returning")
            self.move_return_from_pick()
            raise GraspMissed("The fingers closed past the object width; nothing was grasped. "
                              "Run observe again before retrying.")
        self.stage("pick_lift")
        self.move("pick_lift")

    def put_down(self):
        self.stage("move_to_place")
        self.move("move_to_place")
        self.stage("place_descend")
        self.move("place_descend")
        self.stage("place_open")
        self.gripper(self.plan["open_position"], settle_s=0.6)
        self.holding_object_possible = False
        self.release_completed = True
        self.stage("place_lift")
        self.move("place_lift")
        self.stage("returning")
        self.move("return_ready")
        self.stage("stow_close")
        self.gripper(CLOSED_POSITION, settle_s=0.6)
        self.last_completed_stage = self.current_stage

    def move_return_from_pick(self, *, close=True):
        start = self.plan["segments"]["pick_lift"]["waypoints"][-1]
        ready = self.plan["segments"]["to_ready"]["waypoints"][-1]
        times = timed([ready], start, max_joint_speed=math.radians(self.config["joint_speed_deg_s"]))
        self.check_cancel()
        self.device.follow_arm_trajectory(self.claim, [ready], times, self.cancel)
        if close:
            self.gripper(CLOSED_POSITION, settle_s=0.6)

    def measured(self):
        plan_ = self.plan
        return {"ok": True, "grasp_mode": plan_["grasp_mode"], "pick_pixel": plan_["pick_pixel"],
                "pick_body_mm": plan_["pick_mm"],
                "object_width_mm": round(plan_["object_width_mm"], 1),
                "object_length_mm": round(plan_["object_length_mm"], 1),
                "object_height_mm": round(plan_["object_height_mm"], 1),
                "gripper_open_width_mm": round(plan_["open_width_mm"], 1),
                "gripper_close_width_mm": round(plan_["close_width_mm"], 1),
                "grasp_checked": self.grasp is not None and self.grasp["detected"] is not None}

    def result(self):
        plan_ = self.plan
        result = {**self.measured(), "place_body_mm": plan_["place_mm"], "transfer_completed": True,
                  **self.progress()}
        if plan_["place_pixel"] is not None:
            result["place_pixel"] = plan_["place_pixel"]
        return result


# Fingers this much wider than where they stopped on the object have been opened since (about 4 mm).
HELD_OPEN_TOLERANCE = 0.03


def still_held(device, side, grasp, samples=3):
    """Whether the object of ``grasp`` is still between the fingers; None without fresh feedback."""
    seen = None
    for index in range(samples):
        if index:
            time.sleep(0.1)
        state = device.gripper_state().get(side)
        position = feedback_position(state)
        if position is None:
            continue
        if position >= grasp["stopped_position"] - HELD_OPEN_TOLERANCE and touching(
                grasp["commanded_position"], position, feedback_effort(state)):
            return True
        seen = False
    return seen


class ObjectLost(RuntimeError):
    """The object carried since the pick is no longer between the fingers."""
    code = "OBJECT_LOST"


class GripperFeedbackUnavailable(RuntimeError):
    """The finger position could not be read, so the grasp was not verified and nothing was carried."""
    code = "GRIPPER_FEEDBACK_UNAVAILABLE"


class GraspMissed(RuntimeError):
    """Nothing was between the fingers; the arm has returned with the gripper empty."""

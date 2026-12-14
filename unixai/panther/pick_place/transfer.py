"""Plan and run one top-down pick and place with a Panther arm.

Everything is planned before the first command: table, object size and
closing direction from the saved depth, both placements, and every joint
waypoint. An unreachable or unsafe request is rejected with no motion.

Sequence (all poses in ``body_link``):

1. Move to the configured ready pose (joint space). The hand hangs low at the
   vendor rest pose and its fingers hit the base if opened there.
2. Open to the object width plus a margin.
3. Move above the object (joint space), descend in a straight line.
4. Close to a command a few millimetres narrower than the object, and check
   where the fingers stopped.
5. Lift straight up, move across at the approach height (optional yaw turn),
   descend straight onto the placement, open, lift straight up.
6. Return to the ready pose and close the empty gripper.
"""

from __future__ import annotations

import math

import numpy as np

from .geometry import decode_depth, intrinsics_matrix, pixel, transform
from .gripper import CLOSED_POSITION, GripperCurve, feedback_position
from .kinematics import IKError, Chain, straight_path, timed, top_down_rotation
from .scene import (SceneError, check_place_area, estimate_object, finger_obstacles, image_directions,
                    table_point)

# Right-arm postures that reach top grasps in front of Panther (from the
# bundled URDF). The left arm uses their mirror image.
TOP_GRASP_SEEDS_DEG = ((48, -92, -1, -157, -126, 47, 8, 39),
                       (32, -92, -1, -149, -119, 65, 9, 39),
                       (30, -78, -44, 147, -127, 111, 37, -39))
MIRROR_SIGNS = (-1.0, 1.0, -1.0, -1.0, 1.0, -1.0, -1.0, 1.0)
MAX_BASE_SHIFT_M = 0.01
MAX_BASE_TURN_RAD = math.radians(1.0)
MAX_LIFT_SHIFT_M = 0.003
# Finger thickness along the closing axis and width across it (metres).
DEFAULT_FINGER_M = (0.015, 0.030)


class TransferRejected(ValueError):
    """Rejected during planning; nothing has moved."""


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
    if abs(lift - before) > MAX_LIFT_SHIFT_M:
        raise TransferRejected("The lift moved after the photograph; run observe again")
    if odom is None or odom["frame_id"] != reference["frame_id"]:
        raise TransferRejected("Base odometry is unavailable; run observe again")
    turn = abs((odom["yaw"] - reference["yaw"] + math.pi) % (2 * math.pi) - math.pi)
    if math.hypot(odom["x"] - reference["x"], odom["y"] - reference["y"]) > MAX_BASE_SHIFT_M or turn > MAX_BASE_TURN_RAD:
        raise TransferRejected("The base moved after the photograph; run observe again")


def grasp_seeds(side, ready_q):
    signs = np.ones(8) if side == "right" else np.asarray(MIRROR_SIGNS)
    return [np.asarray(ready_q, dtype=float)] + [np.radians(seed) * signs for seed in TOP_GRASP_SEEDS_DEG]


def plan(observation, config, chain, limits, current_q, ready_q, curve: GripperCurve, *,
         selected, displacement_mm=None, rotation_deg=0.0, side="right", fingers_m=DEFAULT_FINGER_M):
    metadata = observation["metadata"]
    width_px, height_px = metadata["width"], metadata["height"]
    k = intrinsics_matrix(metadata["intrinsics"]["K"])
    camera = transform(metadata["camera_pose"])
    depth = decode_depth(observation["depth_zlib"], width_px, height_px)
    pick_pixel = pixel(selected[0], width_px, height_px)
    try:
        scene = estimate_object(depth, k, camera, pick_pixel)
    except SceneError as exc:
        raise TransferRejected(str(exc)) from None
    width_mm = scene["width_m"] * 1000
    height_m = scene["height_m"]
    if width_mm < 3:
        raise TransferRejected("The selected object is too thin to grasp")
    if width_mm > curve.max_width - 10:
        raise TransferRejected(f"Object is {width_mm:.0f} mm wide; the gripper opens to {curve.max_width:.0f} mm")
    if height_m < 0.015:
        raise TransferRejected("The selected object is too flat for a top grasp (under 15 mm)")
    open_width = min(curve.max_width, width_mm + config["open_margin_mm"])
    close_width = max(0.0, width_mm - config["squeeze_mm"])
    normal = scene["table_normal"]
    grasp_above = max(0.010, height_m - config["grasp_depth_mm"] / 1000)
    pick = scene["centre"] + normal * grasp_above

    if displacement_mm is None:
        place_pixel = pixel(selected[1], width_px, height_px)
        try:
            place_centre = table_point(k, camera, place_pixel, scene["table_point"], normal)
        except SceneError as exc:
            raise TransferRejected(str(exc)) from None
    else:
        place_pixel = None
        right, down = image_directions(camera, normal)
        place_centre = scene["centre"] + (right * displacement_mm[0] + down * displacement_mm[1]) / 1000
    radius = max(scene["width_m"], scene["length_m"]) / 2 + 0.015
    try:
        check_place_area(scene, k, camera, (width_px, height_px), place_centre, radius)
    except SceneError as exc:
        raise TransferRejected(str(exc)) from None
    place = place_centre + normal * (grasp_above + config["place_release_height_mm"] / 1000)

    approach = config["approach_height_mm"] / 1000
    up = np.array([0.0, 0.0, approach])
    axes = [scene["closing_axis"], -scene["closing_axis"]]
    if scene["length_m"] < 1.15 * scene["width_m"]:
        # Nearly round: any closing direction fits; try more of them.
        base = scene["closing_axis"]
        for degrees in range(30, 180, 30):
            turn = np.radians(degrees)
            rotated = np.array([base[0] * math.cos(turn) - base[1] * math.sin(turn),
                                base[0] * math.sin(turn) + base[1] * math.cos(turn), 0.0])
            axes += [rotated, -rotated]
    turn = -math.radians(rotation_deg)  # Positive request = clockwise from above.
    # Fingers descend open at the pick; at the placement they arrive closed and open there.
    pick_opening = (open_width / 1000, open_width / 1000)
    place_opening = (close_width / 1000, open_width / 1000)
    place_tip = grasp_above + config["place_release_height_mm"] / 1000
    failures, blocked = [], []
    for axis in axes:
        place_axis = np.array([axis[0] * math.cos(turn) - axis[1] * math.sin(turn),
                               axis[0] * math.sin(turn) + axis[1] * math.cos(turn), 0.0])
        obstacle = None
        for where, centre, closing, opening, tip in (
                ("beside the object", scene["centre"], axis, pick_opening, grasp_above),
                ("at the placement", place_centre, place_axis, place_opening, place_tip)):
            _, height = finger_obstacles(scene, centre, closing, opening, tip, fingers_m)
            if height is not None:
                obstacle = (height, where)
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
            above = None
            for seed in grasp_seeds(side, ready_q):
                try:
                    above = chain.solve(poses["pick_above"], seed, limits, rest=ready_q)
                    break
                except IKError as exc:
                    failure = exc
            if above is None:
                raise failure
            descend = straight_path(chain, above, poses["pick_above"], poses["pick"], limits)
            transit = straight_path(chain, above, poses["pick_above"], poses["place_above"], limits,
                                    step_m=0.02)
            place_above = transit[-1]
            place_descend = straight_path(chain, place_above, poses["place_above"], poses["place"], limits)
        except IKError as exc:
            failures.append(str(exc))
            continue
        speed = math.radians(config["joint_speed_deg_s"])
        linear = config["linear_speed_mm_s"] / 1000

        def segment(start, points, length=None):
            return {"waypoints": [list(map(float, p)) for p in points],
                    "times": timed(points, start, max_joint_speed=speed, path_length=length,
                                   linear_speed=linear if length is not None else None)}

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
            "segments": segments, "scene": scene, "pick_pixel": pick_pixel, "place_pixel": place_pixel,
            "pick_mm": (pick * 1000).tolist(), "place_mm": (place * 1000).tolist(),
            "object_width_mm": width_mm, "object_length_mm": scene["length_m"] * 1000,
            "object_height_mm": height_m * 1000,
            "open_position": curve.position(open_width), "close_position": curve.position(close_width),
            "open_width_mm": open_width, "close_width_mm": close_width,
            "closing_axis": axis.tolist(), "place_closing_axis": place_axis.tolist(),
        }
    if not failures:
        height, where = max(blocked)
        raise TransferRejected(f"The open fingers would hit something {height * 1000:.0f} mm high {where}; "
                               "move it away or choose another spot")
    reason = "The arm cannot reach the object or placement with a vertical grasp: " + failures[0]
    if blocked:
        reason += " (other gripper directions would hit a neighbouring object)"
    raise TransferRejected(reason)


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
        self.device.follow_arm_trajectory(self.claim, segment["waypoints"], segment["times"], self.cancel)
        target = segment["waypoints"][-1]
        names = self.claim_names()
        actual = self.device.joint_positions()
        error = max(abs(actual[joint] - value) for joint, value in zip(names, target))
        if error > math.radians(1.5):
            raise RuntimeError(f"Arm stopped {math.degrees(error):.1f} deg from the {name} target")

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
            value = feedback_position(self.device.gripper_state().get(self.side))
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
        command = self.plan["close_position"]
        stopped = self.gripper(command, settle_s=0.6)
        # Fingers stopped short of the narrower command => something is between them.
        detected = None if stopped is None else command - stopped >= 0.012
        self.grasp = {"commanded_position": command, "stopped_position": stopped, "detected": detected,
                      "method": "finger_stop_position"}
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
        if detected is False and self.config["abort_on_missed_grasp"]:
            self.stage("pick_lift")
            self.move("pick_lift")
            self.stage("missed_open")
            self.gripper(self.plan["open_position"], settle_s=0.6)
            self.holding_object_possible = False
            self.stage("returning")
            self.move_return_from_pick()
            raise GraspMissed("The fingers closed past the object width; nothing was grasped. "
                              "Run observe again before retrying.")
        self.stage("pick_lift")
        self.move("pick_lift")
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
        return self.result()

    def move_return_from_pick(self, *, close=True):
        start = self.plan["segments"]["pick_lift"]["waypoints"][-1]
        ready = self.plan["segments"]["to_ready"]["waypoints"][-1]
        times = timed([ready], start, max_joint_speed=math.radians(self.config["joint_speed_deg_s"]))
        self.check_cancel()
        self.device.follow_arm_trajectory(self.claim, [ready], times, self.cancel)
        if close:
            self.gripper(CLOSED_POSITION, settle_s=0.6)

    def result(self):
        plan_ = self.plan
        result = {"ok": True, "pick_pixel": plan_["pick_pixel"],
                  "pick_body_mm": plan_["pick_mm"], "place_body_mm": plan_["place_mm"],
                  "object_width_mm": round(plan_["object_width_mm"], 1),
                  "object_length_mm": round(plan_["object_length_mm"], 1),
                  "object_height_mm": round(plan_["object_height_mm"], 1),
                  "gripper_open_width_mm": round(plan_["open_width_mm"], 1),
                  "gripper_close_width_mm": round(plan_["close_width_mm"], 1),
                  "grasp_checked": self.grasp is not None and self.grasp["detected"] is not None,
                  "transfer_completed": True, **self.progress()}
        if plan_["place_pixel"] is not None:
            result["place_pixel"] = plan_["place_pixel"]
        return result


class GripperFeedbackUnavailable(RuntimeError):
    """The finger position could not be read, so the grasp was not verified and nothing was carried."""
    code = "GRIPPER_FEEDBACK_UNAVAILABLE"


class GraspMissed(RuntimeError):
    """Nothing was between the fingers; the arm has returned with the gripper empty."""

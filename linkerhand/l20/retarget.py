"""Calibrated, projection-based retargeting with stable gesture anchors.

Input is 2D pixels plus confidence, NOT 3D coordinates. Angles are projected
estimates. Named poses are explicit constraints, not an inverse-kinematics claim.
"""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

FINGERS = ("thumb", "index", "middle", "ring", "pinky")
ACTIVE = tuple(range(11)) + tuple(range(15, 20))


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def bend(a, b, c):
    u = (a[0] - b[0], a[1] - b[1])
    v = (c[0] - b[0], c[1] - b[1])
    norm = math.hypot(*u) * math.hypot(*v)
    if norm < 1e-6:
        raise ValueError("degenerate finger segment")
    return math.pi - math.acos(max(-1, min(1, (u[0]*v[0] + u[1]*v[1])/norm)))


def features(points):
    if len(points) != 21 or any(len(p) < 3 or not all(math.isfinite(float(x)) for x in p[:3]) for p in points):
        raise ValueError("expected 21 finite 2D keypoints with confidence")
    if any(float(p[2]) < 0.3 for p in points):
        raise ValueError("retarget requires confidence >=0.3 on every hand joint")
    scale = distance(points[5], points[17])
    if scale < 8:
        raise ValueError("palm too small for calibrated retargeting")
    angles = {}
    extension = {}
    for finger, base in zip(FINGERS[1:], (5, 9, 13, 17)):
        mcp = bend(points[0], points[base], points[base+1])
        pip = bend(points[base], points[base+1], points[base+2])
        dip = bend(points[base+1], points[base+2], points[base+3])
        angles[finger] = (mcp, pip, dip)
        length = sum(distance(points[i], points[i+1]) for i in range(base, base+3))
        extension[finger] = distance(points[base], points[base+3]) / max(length, 1e-6)
    angles["thumb"] = (bend(points[1], points[2], points[3]), bend(points[2], points[3], points[4]))
    extension["thumb"] = distance(points[4], points[5]) / scale
    pinch = {finger: distance(points[4], points[tip])/scale
             for finger, tip in zip(FINGERS[1:], (8, 12, 16, 20))}
    return angles, extension, pinch


def partial_angles(points):
    """Estimate each bend only from the points it actually depends on."""
    if not isinstance(points, (list, tuple)) or len(points) != 21:
        raise ValueError("expected 21 hand keypoints")

    def measure(indices):
        try:
            selected = [points[i] for i in indices]
            if any(len(p) < 3 or not all(math.isfinite(float(x)) for x in p[:3])
                   or float(p[2]) < .3 for p in selected):
                return None
            return bend(*selected)
        except (TypeError, ValueError, OverflowError):
            return None

    result = {finger: (measure((0, b, b+1)), measure((b, b+1, b+2)),
                       measure((b+1, b+2, b+3)))
              for finger, b in zip(FINGERS[1:], (5, 9, 13, 17))}
    result["thumb"] = (measure((1, 2, 3)), measure((2, 3, 4)))
    return result


def visible(points, indices):
    try:
        return all(len(points[i]) >= 3 and float(points[i][2]) >= .3
                   and all(math.isfinite(float(v)) for v in points[i][:3]) for i in indices)
    except (TypeError, ValueError, IndexError):
        return False


def classify(angles, extension, pinch):
    """Abstain on intermediate poses; never infer a digit from finger count alone."""
    straight = {f: extension[f] > 0.88 and angles[f][1] < 0.45 for f in FINGERS[1:]}
    curled = {f: extension[f] < 0.7 or angles[f][1] > 1.1 for f in FINGERS[1:]}
    if pinch["index"] < 0.20 and pinch["middle"] < 0.25 and curled["ring"] and curled["pinky"]:
        return "7"
    if pinch["index"] < 0.20 and all(straight[f] for f in ("middle", "ring", "pinky")):
        return "ok_gesture"
    thumb_out = extension["thumb"] > 0.7 and max(angles["thumb"]) < 0.55
    if all(straight.values()) and thumb_out:
        return "5"
    if (all(curled[f] for f in ("middle", "ring", "pinky"))
            and angles["index"][0] < 0.5 and angles["index"][1] > 1.0):
        return "9"
    if all(curled.values()):
        # A thumbs-up is a fist with the thumb held straight. The projected
        # extension ratio is unreliable when the thumb lies over the fist, but
        # a wrapped thumb is visibly bent at the IP joint, so use the bend too.
        thumb_straight = max(angles["thumb"]) < 0.7
        return "thumb_up_gesture" if (thumb_out or thumb_straight) else "0"
    if straight["pinky"] and all(curled[f] for f in ("index", "middle", "ring")) and thumb_out:
        return "6"
    if all(curled[f] for f in ("middle", "ring", "pinky")):
        if angles["index"][0] < 0.5 and angles["index"][1] > 1.0:
            return "9"
        if straight["index"]:
            if thumb_out:
                return "8"
            if extension["thumb"] < 0.5:
                return "1"
    # Two and three do not depend on the thumb, and gating them on a projected
    # thumb made a correct V abstain whenever the thumb was occluded or out.
    for label, opened, closed in (("2", ("index", "middle"), ("ring", "pinky")),
                                  ("3", ("index", "middle", "ring"), ("pinky",))):
        if all(straight[f] for f in opened) and all(curled[f] for f in closed):
            return label
    # Four straight fingers: the thumb is the only difference between 4 and 5.
    # Without a confident thumb this abstains instead of choosing a wrong digit.
    if all(straight[f] for f in ("index", "middle", "ring", "pinky")):
        return "5" if thumb_out else ("4" if extension["thumb"] < 0.5 else None)
    return None


def thumb_axes(points):
    """Return continuous 2D spread/opposition proxies in a palm-local frame.

    These are geometric control features, not a recovered 3D twist. The frame
    follows the wrist and index/pinky bases, including a mirrored camera image.
    """
    width = distance(points[5], points[17])
    length = distance(points[0], points[9])
    if width < 8 or length < 8:
        raise ValueError("palm too small for thumb axes")
    # Outward points toward the thumb side; longitudinal points to the fingers.
    outward = ((points[5][0]-points[17][0])/width,
               (points[5][1]-points[17][1])/width)
    longitudinal = ((points[9][0]-points[0][0])/length,
                    (points[9][1]-points[0][1])/length)
    # Orthogonalize so palm skew does not couple the two projections.
    projection = sum(a*b for a, b in zip(outward, longitudinal))
    outward = tuple(a-projection*b for a, b in zip(outward, longitudinal))
    norm = math.hypot(*outward)
    if norm < 0.2:
        raise ValueError("edge-on palm cannot resolve thumb axes")
    outward = tuple(a/norm for a in outward)
    # Thumb direction from the proximal phalanx (2->3). It stays visible when
    # the tip folds behind the fingers, which is exactly when a tip-only
    # estimate used to freeze adduction.
    if visible(points, (2, 3)):
        direction = (points[3][0]-points[2][0], points[3][1]-points[2][1])
    else:
        direction = (points[2][0]-points[1][0], points[2][1]-points[1][1])
    norm = math.hypot(*direction)
    if norm < 2:
        raise ValueError("thumb direction is unresolved")
    lateral = sum(a*b/norm for a, b in zip(direction, outward))
    forward = sum(a*b/norm for a, b in zip(direction, longitudinal))
    spread = max(0.0, min(1.0, math.atan2(max(0.0, lateral), max(0.0, forward))/(math.pi/2)))
    # Adduction: the thumb rests over the finger bases. Distance to the nearest
    # index/middle base is far more stable than a tip that folds out of sight.
    if visible(points, (4,)):
        target = points[4]
    elif visible(points, (3,)):
        target = points[3]
    else:
        target = points[2]
    bases = [points[i] for i in (5, 6, 9, 10) if visible(points, (i,))]
    if not bases:
        raise ValueError("index/middle bases are unresolved")
    reach = min(distance(target, point) for point in bases) / width
    opposition = max(0.0, min(1.0, (1.2 - reach)))
    return spread, opposition


class Calibration:
    def __init__(self, side, directory=None, urdf_side=None):
        directory = Path(directory or Path(__file__).with_name("calibration"))
        data = json.loads((directory / f"g20_{side}_G20.json").read_text())
        # The right L25NS export is not a verified L20-10 model. Calibrated
        # mapping may use the verified left URDF limits for the right table;
        # only the coupled kinematic solver needs the side-specific geometry.
        limit_side = urdf_side or side
        root = ET.parse(directory / f"linkerhand_g20_{limit_side}.urdf").getroot()
        self.joints = data["joints"]
        self.limits = {j.attrib["name"]: (float(j.find("limit").attrib["lower"]), float(j.find("limit").attrib["upper"]))
                       for j in root.findall("joint") if j.find("limit") is not None}
        for name, joint in self.joints.items():
            values = joint["angle_rad"]
            if len(values) != 256 or not all(math.isfinite(v) for v in values):
                raise ValueError(f"invalid angle table: {name}")

    def angle(self, name, command):
        return self.joints[name]["angle_rad"][max(0, min(255, round(command)))]

    def inverse(self, name, desired):
        lower, upper = self.limits[name]
        desired = max(lower, min(upper, desired))
        table = self.joints[name]["angle_rad"]
        # Both table and URDF must permit a command; offsets are not silently
        # added because their frame convention is undocumented in this bundle.
        valid = [u for u, a in enumerate(table) if lower <= a <= upper]
        return min(valid, key=lambda u: abs(table[u] - desired))

    def coupled(self, proximal, distal, a, b):
        pa, da = self.joints[proximal]["angle_rad"], self.joints[distal]["angle_rad"]
        pl, pu = self.limits[proximal]
        dl, du = self.limits[distal]
        if a is None and b is None:
            raise ValueError("coupled joint has no reliable observation")
        a = max(pl, min(pu, a)) if a is not None else None
        b = max(dl, min(du, b)) if b is not None else None
        valid = [u for u in range(256) if pl <= pa[u] <= pu and dl <= da[u] <= du]
        return min(valid, key=lambda u: ((pa[u]-a)**2 if a is not None else 0)
                   + ((da[u]-b)**2 if b is not None else 0))


class Retargeter:
    def __init__(self, global_config, calibration_dir=None):
        plugins = global_config.get("plugins", {})
        gesture = plugins.get("hand_gesture", {})
        servo = plugins.get("servo", {})
        right_verified = bool(servo.get("right_urdf_verified", False))
        self.calibrations = {}
        for side in ("left", "right"):
            limit_side = side if side == "left" or right_verified else "left"
            self.calibrations[side] = Calibration(
                side, calibration_dir, urdf_side=limit_side)
        self.anchors = {}
        self.references = {}
        self.smoothing_s = max(0.02, float(servo.get("smoothing_s", 0.15)))
        for side in ("left", "right"):
            poses = {str(k): list(v) for k, v in gesture.get(f"{side}_number_poses", {}).items()}
            poses.update({k: list(v) for k, v in gesture.get(f"{side}_poses", {}).items()})
            self.anchors[side] = poses
            opened, closed = servo.get(f"{side}_open_pose"), servo.get(f"{side}_fist_pose")
            if opened is not None and closed is not None:
                self.references[side] = (list(opened), list(closed))

    @staticmethod
    def _blend(calibration, name, bend_angle, extension_ratio, open_cmd, fist_cmd):
        """Interpolate one joint between its calibrated open and fist angles.

        When a finger curls toward the camera its projected segments stay
        nearly collinear, so the 2D bend angle understates the flexion.
        Foreshortening is the reliable cue in that case; taking the stronger
        of the two cues stops the ring and pinky from reading as extended.
        """
        open_angle = calibration.angle(name, open_cmd)
        fist_angle = calibration.angle(name, fist_cmd)
        span = fist_angle - open_angle
        if abs(span) < 1e-6:
            return None
        bend_curl = (bend_angle - open_angle) / span
        bend_curl = max(0.0, min(1.0, bend_curl))
        if extension_ratio is None:
            curl = bend_curl
        else:
            ext_curl = (0.92 - float(extension_ratio)) / (0.92 - 0.55)
            ext_curl = max(0.0, min(1.0, ext_curl))
            curl = max(bend_curl, 0.35*bend_curl + 0.65*ext_curl)
        return open_angle + curl * span

    def map(self, points, side, state, now, open_pose):
        complete = True
        try:
            angles, extension, pinch = features(points)
        except (ValueError, TypeError, OverflowError):
            angles = partial_angles(points)
            extension, pinch, complete = {}, {}, False
        calibration = self.calibrations[side]
        opened, closed = self.references.get(side, (open_pose, open_pose))
        # The caller supplies measured positions as the initial reference.
        # Later incomplete observations retain the last target, never open_pose.
        target = list(state.get("filtered", open_pose))
        observed = set()
        for finger, index in zip(FINGERS[1:], range(1, 5)):
            mcp, pip, dip = angles[finger]
            ext = extension.get(finger)
            if mcp is not None:
                angle = self._blend(calibration, f"{finger}_mcp_pitch", mcp, ext,
                                    opened[index], closed[index])
                if angle is not None:
                    target[index] = calibration.inverse(f"{finger}_mcp_pitch", angle)
                    observed.add(index)
            tip_angle = pip if pip is not None else dip
            if tip_angle is not None:
                a = self._blend(calibration, f"{finger}_pip", tip_angle, ext,
                                opened[15+index], closed[15+index])
                b = self._blend(calibration, f"{finger}_dip",
                                dip if dip is not None else tip_angle, ext,
                                opened[15+index], closed[15+index])
                if a is not None or b is not None:
                    target[15+index] = calibration.coupled(
                        f"{finger}_pip", f"{finger}_dip", a, b)
                    observed.add(15+index)
        if angles["thumb"][0] is not None:
            angle = self._blend(calibration, "thumb_cmc_pitch", angles["thumb"][0],
                                None, opened[0], closed[0])
            if angle is not None:
                target[0] = calibration.inverse("thumb_cmc_pitch", angle)
                observed.add(0)
        axis_info = {}
        try:
            if not complete and not visible(points, (0, 1, 2, 5, 9, 17)):
                raise ValueError("thumb frame keypoints are not reliable")
            spread, opposition = thumb_axes(points)
            axis_info = {"spread": spread, "opposition": opposition}
            if opposition is not None:
                # Calibrated pinch direction, taken from the URDF solution:
                # adduction closes the thumb by turning CMC roll to its maximum
                # and flexing MCP. Driving CMC yaw toward zero instead rotated
                # the thumb the opposite way, which is why only the preset OK
                # (an anchor) looked correct.
                weight = max(0.0, min(1.0, opposition))

                def toward(name, goal_command, open_command):
                    start = calibration.angle(name, open_command)
                    goal = calibration.angle(name, goal_command)
                    return start + weight * (goal - start)

                for name, index, goal_command in (("thumb_cmc_roll", 5, 0),
                                                  ("thumb_cmc_yaw", 10, 220)):
                    target[index] = calibration.inverse(
                        name, toward(name, goal_command, opened[index]))
                    observed.add(index)
                mcp = toward("thumb_mcp", 210, opened[15])
                ip = toward("thumb_ip", 210, opened[15])
                target[15] = calibration.coupled("thumb_mcp", "thumb_ip", mcp, ip)
                observed.add(15)
        except ValueError as error:
            axis_info = {"held_reason": str(error)}
        if angles["thumb"][1] is not None:
            a = self._blend(calibration, "thumb_mcp", angles["thumb"][1], None,
                            opened[15], closed[15])
            b = self._blend(calibration, "thumb_ip", angles["thumb"][1], None,
                            opened[15], closed[15])
            if a is not None or b is not None:
                target[15] = calibration.coupled("thumb_mcp", "thumb_ip", a, b)
                observed.add(15)
        if not observed:
            raise ValueError("no reliable joint observations; holding all joints")
        # A partial hand may update joints, but cannot activate a whole-hand
        # gesture preset based on stale or missing features.
        label = classify(angles, extension, pinch) if complete else None
        if label != state.get("candidate"):
            state.update(candidate=label, candidate_since=now, candidate_frames=1)
        else:
            state["candidate_frames"] = state.get("candidate_frames", 0) + 1
        stable = (label is not None and state["candidate_frames"] >= 3
                  and now - state["candidate_since"] >= 0.18)
        anchor = self.anchors[side].get(label) if stable else None
        if anchor is not None:
            if len(anchor) != 20 or any(type(v) is not int or not 0 <= v <= 255 for v in anchor):
                raise ValueError("invalid configured gesture anchor")
            target = list(anchor)
            observed = set(ACTIVE)
        # Exponential smoothing in calibrated angle space, independent of FPS.
        dt = max(0, min(0.2, now - state.get("last_time", now)))
        alpha = 1 - math.exp(-dt / self.smoothing_s) if "filtered" in state else 1.0
        previous = state.get("filtered", list(target))
        filtered = list(target)
        active_names = {j["motor_index"]: name for name, j in calibration.joints.items()
                        if name not in ("thumb_ip", "index_dip", "middle_dip", "ring_dip", "pinky_dip")}
        for index in ACTIVE:
            if index not in observed:
                filtered[index] = previous[index]
                continue
            name = active_names[index]
            angle = calibration.angle(name, previous[index]) + alpha * (
                calibration.angle(name, target[index]) - calibration.angle(name, previous[index]))
            filtered[index] = calibration.inverse(name, angle)
        filtered[11:15] = [0]*4
        state.update(filtered=filtered, last_time=now, gesture=label if anchor is not None else None,
                     mapping_mode="gesture_anchor" if anchor is not None else "projected_angles",
                     pinch=dict(pinch), thumb_axes=axis_info,
                     observed_indices=sorted(observed),
                     held_indices=sorted(set(ACTIVE)-observed),
                     partial_observation=not complete)
        return filtered

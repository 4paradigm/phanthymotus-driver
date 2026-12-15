"""Review-only folding waypoints from stable garment landmarks. Never commands motion."""
import numpy as np


def _unit(v):
    n = np.linalg.norm(v)
    if not np.isfinite(n) or n < 1e-6:
        raise ValueError("Degenerate garment geometry")
    return v / n


def _shirt_axes(points):
    """Return center, width axis, up axis (toward the collar) and plane normal."""
    left = np.asarray(points["left_sleeve_tip"], float)
    right = np.asarray(points["right_sleeve_tip"], float)
    x_axis = _unit(right - left)
    center = (left + right) / 2
    if "collar" in points:
        up = np.asarray(points["collar"], float) - center
    elif {"left_hem", "right_hem"} <= set(points):
        up = center - (np.asarray(points["left_hem"], float)
                       + np.asarray(points["right_hem"], float)) / 2
    else:
        raise ValueError("Need a collar or both hem corners to fix orientation")
    y_axis = _unit(up - up.dot(x_axis) * x_axis)
    return center, x_axis, y_axis, _unit(np.cross(x_axis, y_axis))


def _step(name, grasp, place, normal, clearance, lift):
    grasp, place = np.asarray(grasp, float), np.asarray(place, float)
    return {
        "name": name, "review_only": True,
        "grasp_mm": grasp.round(1).tolist(), "place_mm": place.round(1).tolist(),
        "move_axis": normal.round(3).tolist(),
        "waypoints_mm": {
            "approach": (grasp + normal * clearance).round(1).tolist(),
            "grasp": grasp.round(1).tolist(),
            "lift": (grasp + normal * lift).round(1).tolist(),
            "transport": (place + normal * lift).round(1).tolist(),
            "place": place.round(1).tolist(),
            "retreat": (place + normal * clearance).round(1).tolist(),
        },
    }


def plan_folds(points_mm, clearance_mm=40.0, lift_mm=60.0, frame="unspecified"):
    """Build sleeve-then-hem fold waypoints. Returns data only, no robot commands."""
    missing = [k for k in ("left_sleeve_tip", "right_sleeve_tip") if k not in points_mm]
    if missing:
        raise ValueError("Missing sleeve landmarks: " + ", ".join(missing))
    center, x_axis, y_axis, normal = _shirt_axes(points_mm)
    half_width = np.linalg.norm(
        np.asarray(points_mm["right_sleeve_tip"], float) - center)

    steps = []
    for side, sign in (("left", 1.0), ("right", -1.0)):
        grasp = np.asarray(points_mm[side + "_sleeve_tip"], float)
        place = grasp + sign * 0.9 * half_width * x_axis
        steps.append(_step("fold_" + side + "_sleeve", grasp, place, normal,
                           clearance_mm, lift_mm))

    if {"left_hem", "right_hem"} <= set(points_mm):
        hem = (np.asarray(points_mm["left_hem"], float)
               + np.asarray(points_mm["right_hem"], float)) / 2
        place = hem + 0.85 * np.linalg.norm(hem - center) * y_axis
        steps.append(_step("fold_hem", hem, place, normal, clearance_mm, lift_mm))

    return {"frame": frame, "executable": False, "review_only": True,
            "axes": {"x": x_axis.round(3).tolist(), "y": y_axis.round(3).tolist(),
                     "normal": normal.round(3).tolist()},
            "steps": steps, "missing": missing}

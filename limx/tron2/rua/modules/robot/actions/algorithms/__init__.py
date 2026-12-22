"""Intermediate-layer algorithms for RUA robot actions.

Holds all math, coordinate transformations, semantic grasp orientation planners,
camera calibration & 3D<->2D projective geometry, visual overlays, custom IK
solvers, station configuration loaders, and RGB-D tabletop geometry.
"""

from .camera_geometry import (
    HeadCalibrationStore,
    pixel_to_3d_on_plane,
    project_3d_to_pixel,
    solve_head_calibration,
)
from .orientation import (
    build_semantic_orientation,
    compute_eef_delta_goal,
    describe_orientation_axes,
    plan_orientation_waypoints,
    top_down_cam_yaw,
)
from .station import StationConfig, load_station, parse_station_config

_VISUAL_EXPORTS = {
    "draw_coordinate_grid",
    "draw_point_marker",
    "draw_rehearsal_overlay",
    "draw_roi_overlay",
}


def __getattr__(name: str):
    if name in _VISUAL_EXPORTS:
        from . import visual_overlays

        return getattr(visual_overlays, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = [
    "HeadCalibrationStore",
    "StationConfig",
    "build_semantic_orientation",
    "compute_eef_delta_goal",
    "describe_orientation_axes",
    "draw_coordinate_grid",
    "draw_point_marker",
    "draw_rehearsal_overlay",
    "draw_roi_overlay",
    "load_station",
    "parse_station_config",
    "pixel_to_3d_on_plane",
    "plan_orientation_waypoints",
    "project_3d_to_pixel",
    "solve_head_calibration",
    "top_down_cam_yaw",
]

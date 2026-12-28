"""Resolve the requested destination against the current RGB-D snapshot."""
import cv2
import numpy as np

from .container_observation import measured_openings, unique_detections
from .geometry import locate, transform
from .transfer import image_table_axes


def resolve_placement(observation, scene, handeye, options, depth):
    meta = observation['metadata']
    table = np.asarray(scene['table_point_base_mm'], dtype=float)
    normal = np.asarray(scene['table_normal_base'], dtype=float)
    source = np.asarray(scene['centre_base_mm'], dtype=float)
    ee = np.asarray(meta['O_T_EE']).reshape(4, 4, order='F')
    camera = ee @ transform(handeye['EE_T_camera'], 'EE_T_camera')
    intr = meta['calibration']['rgb_intrinsics']
    width, height = meta['width'], meta['height']
    displacement = options.get('displacement_mm')

    # A rotation in place revisits the space occupied by the selected object.
    if displacement is not None and not any(displacement):
        return dict(placement_mode='table')

    axes = image_table_axes(camera, normal)
    if displacement is not None:
        desired = source + axes @ displacement
        table_point = desired - normal * ((desired - table) @ normal)
        local = (table_point / 1000 - camera[:3, 3]) @ camera[:3, :3]
        if not np.isfinite(local).all() or local[2] <= 0 or any(intr['coeffs']):
            raise ValueError('PLACEMENT_UNCONFIRMED: cannot project relative target into the observation')
        pixel = local[:2] / local[2] * [intr['fx'], intr['fy']] + [intr['ppx'], intr['ppy']]
        position = (pixel * 2 / [width, height] - 1).tolist()
    else:
        position = options['target_position']
        pixel = (np.asarray(position) + 1) * [width, height] / 2

    objects = unique_detections(observation['result'].get('objects', ()))
    fallback = [dict(position=position, bbox_area_px2=0)] if np.all(np.abs(position) <= 1) else []
    matches, near_boundary = [], False
    for candidates in (objects, fallback):
        if not candidates:
            continue
        for _, geometry in measured_openings(observation, scene, handeye, candidates, depth):
            bx, by, bw, bh = geometry['bbox']
            if displacement is None:
                inside = cv2.pointPolygonTest(np.asarray(geometry['opening_boundary_px'], np.float32),
                                              tuple(pixel), False) >= 0
                near_boundary |= bx - 3 <= pixel[0] <= bx + bw + 3 and by - 3 <= pixel[1] <= by + bh + 3
            else:
                goal_xy = tuple(desired @ axes)
                inner = (np.asarray(geometry['opening_boundary_base_mm']) @ axes).astype(np.float32)
                outer = (np.asarray(geometry['outer_boundary_base_mm']) @ axes).astype(np.float32)
                inside = cv2.pointPolygonTest(inner, goal_xy, False) >= 0
                near_boundary |= cv2.pointPolygonTest(outer, goal_xy, True) >= -3
            if inside:
                matches.append(geometry)
        # Preserve any rim or ambiguous result from the measured detections.
        if matches or near_boundary:
            break
    if len(matches) == 1:
        geometry = matches[0]
        if displacement is not None:
            rim = np.asarray(geometry['rim_plane_point_base_mm'])
            rim_normal = np.asarray(geometry['rim_plane_normal_base'])
            point = desired + normal * ((rim - desired) @ rim_normal / (normal @ rim_normal))
            geometry = dict(geometry, opening_point_base_mm=point.tolist())
        return dict(placement_mode='container', container_geometry=geometry)
    if matches or near_boundary:
        raise ValueError('PLACEMENT_UNCONFIRMED: target is on a container rim or matches multiple openings')

    # Detection regions also cover boxes for which rim measurement failed.
    for detection in observation.get('object_boxes', ()):
        x1, y1, x2, y2 = detection['bbox']
        if ((x2 - x1) * (y2 - y1) <= .65 * width * height
                and x1 - 3 <= pixel[0] <= x2 + 3 and y1 - 3 <= pixel[1] <= y2 + 3):
            raise ValueError('PLACEMENT_UNCONFIRMED: target overlaps an object without a verified opening')

    if not np.isfinite(pixel).all() or np.any(pixel < 2) or np.any(pixel >= np.array([width, height]) - 2):
        raise ValueError('PLACEMENT_UNCONFIRMED: target is outside the observed tabletop')
    try:
        surface = locate(observation, position, handeye, depth=depth)['base_xyz_mm']
    except ValueError as exc:
        raise ValueError('PLACEMENT_UNCONFIRMED: target lacks reliable tabletop depth') from exc
    if abs((np.asarray(surface) - table) @ normal) > 5:
        raise ValueError('PLACEMENT_UNCONFIRMED: target depth does not match the tabletop')
    return dict(placement_mode='table')

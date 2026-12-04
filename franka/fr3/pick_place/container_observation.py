"""Prepare optional task candidates from the same snapshot as observe."""
import numpy as np

from .alignment import decode_depth
from .container_geometry import measure
from .geometry import locate, transform
from .scene import estimate


def _inside_opening_depth(observation, geometry, depth, handeye):
    """Discriminate an open cavity from the raised surface of a closed carton."""
    meta = observation['metadata']
    intr = meta['calibration']['rgb_intrinsics']
    x, y = geometry['opening_pixel']
    patch = depth[max(0, y-10):y+11, max(0, x-10):x+11]
    valid = patch[(patch > 100) & (patch < 2000)]
    if valid.size < 5:
        return False
    z = np.median(valid) / 1000
    camera = transform(np.asarray(meta['O_T_EE']).reshape(4,4,order='F'), 'O_T_EE')
    camera = camera @ transform(handeye['EE_T_camera'], 'EE_T_camera')
    point = camera[:3,:3] @ [z*(x-intr['ppx'])/intr['fx'], z*(y-intr['ppy'])/intr['fy'], z] + camera[:3,3]
    rim = np.asarray(geometry['rim_plane_point_base_mm']) / 1000
    return (rim-point) @ np.asarray(geometry['rim_plane_normal_base']) >= .012


def unique_detections(objects):
    unique = []
    for item in sorted(objects, key=lambda x: x.get('bbox_area_px2', 0), reverse=True):
        if any(np.linalg.norm(np.subtract(item['position'], other['position'])) < .025 for other in unique):
            continue
        unique.append(item)

    return unique


def measured_openings(observation, scene, handeye, objects, depth):
    height, width = depth.shape
    containers = []
    for item in objects:
        if item.get('bbox_area_px2', 0) > .65 * width * height:
            continue
        try:
            geometry = measure(observation, scene, handeye, item['position'], depth=depth)
        except ValueError:
            continue
        if _inside_opening_depth(observation, geometry, depth, handeye):
            if not any(old['bbox'] == geometry['bbox'] for _, old in containers):
                containers.append((item, geometry))
    return containers


def relative_opening(observation, scene, handeye, displacement_mm, depth):
    """Find the measured opening intersecting the source-relative destination."""
    import cv2
    from .transfer import image_table_axes

    meta = observation['metadata']
    ee = np.asarray(meta['O_T_EE']).reshape(4, 4, order='F')
    camera = ee @ transform(handeye['EE_T_camera'], 'EE_T_camera')
    normal = np.asarray(scene['table_normal_base'], dtype=float)
    axes = image_table_axes(camera, normal)
    desired = np.asarray(scene['centre_base_mm'], dtype=float) + axes @ displacement_mm
    if not np.isfinite(desired).all():
        raise ValueError('CONTAINER_TARGET_NOT_OBSERVED: relative target must be finite')
    objects = unique_detections(observation['result'].get('objects', ()))
    matches = []
    for _, geometry in measured_openings(observation, scene, handeye, objects, depth):
        opening = (np.asarray(geometry['opening_boundary_base_mm']) @ axes).astype(np.float32)
        if cv2.pointPolygonTest(opening, tuple(desired @ axes), False) >= 0:
            matches.append(geometry)
    if len(matches) != 1:
        raise ValueError('CONTAINER_TARGET_NOT_OBSERVED: relative target must lie in exactly one observed opening')
    geometry = matches[0]
    # Keep the requested lateral point as the drop preference on the rim plane.
    rim_point = np.asarray(geometry['rim_plane_point_base_mm'])
    rim_normal = np.asarray(geometry['rim_plane_normal_base'])
    goal = desired + normal * ((rim_point - desired) @ rim_normal / (normal @ rim_normal))
    return dict(geometry, opening_point_base_mm=goal.tolist())


def summarize(observation, objects, handeye):
    meta = observation['metadata']
    width, height = meta['width'], meta['height']
    depth = decode_depth(observation['depth_zlib'], width, height)
    unique = unique_detections(objects)

    foreground, scene = [], None
    for item in unique:
        # Wide background detections provide poor object and container hints.
        if item.get('bbox_area_px2', 0) > .65 * width * height:
            continue
        try:
            point = locate(observation, item['position'], handeye, depth=depth)['base_xyz_mm']
        except ValueError:
            continue
        foreground.append((item, np.asarray(point)))
        if scene is None:
            try:
                scene = estimate(observation, item['position'], handeye, depth=depth)
            except ValueError:
                pass
    if scene is None:
        return dict(container_status='table_unconfirmed', container=None, pick_candidates=[])

    containers = measured_openings(observation, scene, handeye, unique, depth)
    if not containers:
        return dict(container_status='opening_unconfirmed', container=None, pick_candidates=[])

    import cv2
    normal = np.asarray(scene['table_normal_base'])
    table = np.asarray(scene['table_point_base_mm'])
    axis = np.cross(normal, [0., 0., 1.])
    if np.linalg.norm(axis) < .1:
        axis = np.cross(normal, [0., 1., 0.])
    axis /= np.linalg.norm(axis)
    basis = np.column_stack((axis, np.cross(normal, axis)))
    def option(item, geometry):
        outer = np.asarray(geometry['outer_boundary_base_mm'])
        polygon = (outer @ basis).astype(np.float32)
        candidates = [obj for obj, point in foreground
                      if (point-table) @ normal >= 10
                      and cv2.pointPolygonTest(polygon, tuple(point @ basis), False) < 0
                      and obj is not item]
        container = dict(item, opening_bbox_px=geometry['bbox'])
        return dict(container=container, pick_candidates=candidates)

    options = [option(item, geometry) for item, geometry in containers]
    if len(options) == 1:
        return dict(container_status='confirmed', **options[0])
    # On a repeat observation the caller can match its original opening
    # against these geometries, without treating new detections as targets.
    return dict(container_status='ambiguous', container=None, pick_candidates=[],
                container_options=options)

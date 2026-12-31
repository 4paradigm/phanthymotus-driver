"""Render labelled depth fixtures. The planner never sees the fixture name."""

import numpy as np

# Shape, centre XY, diameter or (length, width, height), yaw, fixed obstacles.
# Fixed obstacles are [min xyz, max xyz], in the arm base frame, millimetres.
CASES = {
    "cup": ("cup", (445, 0), (54, 132), 0, []),
    "cup_detour": ("cup", (445, 0), (54, 132), 0, [[309, -55, 0, 340, -35, 138]]),
    "cup_overhead": ("cup", (445, 0), (54, 132), 0, [[428, -20, 150, 475, 20, 172]]),
    "cup_blocked": ("cup", (445, 0), (54, 132), 0, [[375, -120, 0, 397, 120, 200]]),
    "ball": ("sphere", (293, -35), (48,), 0, []),
    "ball_moved": ("sphere", (320, 80), (48,), 0, []),
    "ball_detour": ("sphere", (293, -35), (48,), 0, [[288, -85, 0, 302, -72, 34]]),
    "box": ("box", (316, 0), (94, 38, 54), 0, []),
    "box_rotated": ("box", (316, 0), (94, 38, 54), 43, []),
    "too_wide": ("box", (316, 0), (118, 78, 52), 15, []),
}


def render(shape, xy, dimensions, yaw=0, obstacles=()):
    """Pinhole camera above the table looking along -Z. Z buffer in mm."""
    h, w, focal = 480, 640, 900.0
    k = np.array([[focal, 0, w / 2], [0, focal, h / 2], [0, 0, 1.0]])
    eye = np.array([360.0, 0.0, 810.0])
    transform = np.diag([1.0, -1.0, -1.0, 1.0])
    transform[:3, 3] = eye
    v, u = np.indices((h, w))
    dx, dy = (u - w / 2) / focal, (h / 2 - v) / focal
    x, y = eye[:2] - xy
    depth = np.full((h, w), eye[2])
    rgb = np.full((h, w, 3), [216, 225, 231], dtype=np.uint8)
    grid = (np.mod(dx * depth + eye[0], 50) < 1) | (np.mod(dy * depth, 50) < 1)
    rgb[grid] = [193, 207, 216]
    radius = dimensions[0] / 2

    if shape == "sphere":
        z = eye[2] - radius
        a = dx**2 + dy**2 + 1
        b = x * dx + y * dy - z
        disc = b * b - a * (x * x + y * y + z * z - radius**2)
        mask = disc >= 0
        depth[mask] = (-b[mask] - np.sqrt(disc[mask])) / a[mask]
        shade = (eye[2] - depth[mask] - radius) / radius
        rgb[mask] = np.array([238, 130, 62]) * (0.72 + 0.28 * shade[:, None])
    else:
        # Intersect the top face and sides of a vertical prism/cylinder.
        near = eye[2] - dimensions[-1]
        if shape == "box":
            c, s = np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw))
            entry, exit_ = near, eye[2]
            for delta, ray, span in [
                (c * x + s * y, c * dx + s * dy, dimensions[0]),
                (c * y - s * x, c * dy - s * dx, dimensions[1]),
            ]:
                ray = np.where(ray == 0, 1e-12, ray)
                t1, t2 = (-span / 2 - delta) / ray, (span / 2 - delta) / ray
                entry = np.maximum(entry, np.minimum(t1, t2))
                exit_ = np.minimum(exit_, np.maximum(t1, t2))
            mask = entry < exit_
            depth[mask] = entry[mask]
            rgb[mask] = [209, 128, 46]
            rgb[depth == near] = [250, 177, 78]
        elif shape == "cup":
            a = np.maximum(dx * dx + dy * dy, 1e-12)
            b = x * dx + y * dy
            disc = b * b - a * (x * x + y * y - radius * radius)
            root = np.sqrt(np.maximum(0, disc))
            entry = np.maximum(near, (-b - root) / a)
            mask = (disc >= 0) & (entry < np.minimum(eye[2], (-b + root) / a))
            depth[mask] = entry[mask]
            rgb[mask] = [200, 97, 36]
            rgb[depth == near] = [255, 185, 76]
            inner = radius - 4
            hole = mask & ((x + near * dx) ** 2 + (y + near * dy) ** 2 < inner**2)
            inner_disc = b * b - a * (x * x + y * y - inner * inner)
            depth[hole] = np.minimum(eye[2] - 6, (-b[hole] + np.sqrt(inner_disc[hole])) / a[hole])
            rgb[hole] = [153, 69, 29]
        else:
            raise ValueError("Unsupported fixture")
    # Grounded blocks are observed through depth. A suspended fixture that
    # occludes the target from above comes from the separate workcell layout.
    layout = []
    for x0, y0, z0, x1, y1, z1 in obstacles:
        if z0 > 0:
            layout.append([x0, y0, z0, x1, y1, z1])
            continue
        front = eye[2] - z1
        visible = (
            (x0 <= eye[0] + dx * front)
            & (eye[0] + dx * front <= x1)
            & (y0 <= eye[1] + dy * front)
            & (eye[1] + dy * front <= y1)
        )
        depth[visible] = front
        rgb[visible] = [226, 102, 83]
    return {
        "rgb": rgb,
        "depth_mm": depth.round().astype(np.uint16),
        "mask": mask,
        "K": k,
        "base_from_camera": transform,
        "obstacles_mm": np.array(layout, float).reshape(-1, 6),
    }

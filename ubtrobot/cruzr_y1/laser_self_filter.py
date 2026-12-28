"""Y1 point-cloud mask and near-return diagnostics in the checked base_link frame."""
import math

from base_geometry import BASE_HALF_LENGTH, BASE_HALF_WIDTH


class LaserSelfFilter:
    """Only geometry may omit a point. Raw scan ports are unaffected."""

    HALF_LENGTH_M = BASE_HALF_LENGTH
    HALF_WIDTH_M = BASE_HALF_WIDTH
    # Keep the 105 mm corner cut from 030's factory /pnc/robot_footprint
    # (.325 + .275 - .495), applied to the measured 700 x 600 mm bounds.
    # This is an estimate of the scan plane, independent of the arm envelope.
    CORNER_CUT_M = .105
    DIAGONAL_M = HALF_LENGTH_M + HALF_WIDTH_M - CORNER_CUT_M
    PROFILE = "y1-base-link-700x600-chamfer105"

    def __init__(self, enabled):
        self.enabled = enabled
        self.candidates = {"left": 0, "right": 0}
        self.removed = 0
        self.has_remaining_obstacle = False
        self.nearest = None
        self.near = []

    @classmethod
    def inside(cls, forward, left):
        x, y = abs(forward), abs(left)
        return x <= cls.HALF_LENGTH_M and y <= cls.HALF_WIDTH_M and x + y <= cls.DIAGONAL_M

    def omit(self, forward, left, beam=None):
        if self.inside(forward, left):
            self.candidates["left" if left >= 0. else "right"] += 1
            if self.enabled:
                self.removed += 1
                return True
        # After masking, far returns alone cannot establish a usable obstacle
        # cloud. Allow for float32 rounding at Navi's 6 m near/far boundary.
        distance = math.hypot(forward, left)
        if distance < 6. - 1e-6:
            self.has_remaining_obstacle = True
        if self.nearest is None or distance < self.nearest['radius_m']:
            self.nearest = dict(beam=beam, x_m=forward, y_m=left, radius_m=distance)
        # Keep a support margin for the 5 cm spatial and 10 cm temporal
        # comparisons at the edge of the 70 cm diagnostic area.
        if distance <= .80:
            self.near.append((beam, forward, left))
        return False


class NearReturns:
    """Compare adjacent observations without delaying or vetoing any return.

    Use only two scans. A missing/old pose makes temporal support unknown.
    This deliberately does not model Navi's longer-lived obstacle memory.
    """

    def __init__(self):
        self.previous = None

    def describe(self, scan, mask, now):
        pose = scan.get('diagnostic_pose')
        previous = self.previous
        self.previous = None
        points = mask.near
        aligned = None
        if (isinstance(pose, (list, tuple)) and len(pose) == 3
                and all(type(v) in (int, float) and math.isfinite(v) for v in pose)):
            x, y, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            aligned = [(x + c*f - s*l, y + s*f + c*l) for _, f, l in points]
            self.previous = (now, aligned)
        if aligned is None or previous is None or not 0 < now - previous[0] <= .25:
            previous = None
        # Count independent spatial neighbours in the same scan, including
        # both sides of the 360-degree seam. Bound the work for dense scans.
        local = [(f, l) for _, f, l in points]
        close = [i for i, (f, l) in enumerate(local) if math.hypot(f, l) <= .70]
        isolated = _isolated(local, .05, indices=close)
        unmatched = None
        if previous is not None:
            unmatched = _isolated(aligned, .10, reference=previous[1], indices=isolated)
        return {
            'nearest': mask.nearest,
            'within_0_70_m': len(close),
            'isolated_count': len(isolated),
            'isolated_beams': [points[i][0] for i in isolated[:16]],
            'isolated_returns': _beam_details(scan, [points[i] for i in isolated[:16]]),
            'unmatched_count': len(unmatched) if unmatched is not None else None,
            'unmatched_beams': ([points[i][0] for i in unmatched[:16]]
                                if unmatched is not None else None),
        }


def _beam_details(scan, points):
    """Raw optical evidence for isolated returns, independent of the mask."""
    ranges = scan.get('ranges') or []
    count = len(ranges)
    if not count or not points:
        return []
    intensities = scan.get('intensities') or []
    low, high, step = scan['range_min'], scan['range_max'], scan['angle_increment']
    yaw = scan['mount_to_base']['yaw']
    wrap = abs(count * step - math.tau) <= .5 * step
    details = []
    for i, x, y in points:
        bearing = math.remainder(scan['angle_min'] + i*step + yaw, math.tau)
        strength = intensities[i] if len(intensities) == count else None
        if type(strength) not in (int, float) or not math.isfinite(strength):
            strength = None
        neighbours = {}
        for j in range(i-5, i+6):
            if wrap:
                j %= count
            if 0 <= j < count and j != i:
                r = ranges[j]
                if type(r) in (float, int) and 0 < r and low <= r <= high:
                    neighbours[j] = r
        details.append(dict(beam=i, x_m=x, y_m=y, range_m=ranges[i],
                            ray_yaw_rad=bearing, intensity=strength,
                            valid_neighbours=len(neighbours),
                            farthest_neighbour_m=max(neighbours.values(), default=None)))
    return details


def _isolated(points, radius, *, reference=None, indices=None):
    """Indices with no other point in a small ball, using a spatial hash."""
    grid = {}
    same = reference is None
    for j, (x, y) in enumerate(points if same else reference):
        cell = math.floor(x / radius), math.floor(y / radius)
        grid.setdefault(cell, []).append((j, x, y))
    result = []
    for i in range(len(points)) if indices is None else indices:
        x, y = points[i]
        a, b = math.floor(x / radius), math.floor(y / radius)
        if not any((not same or j != i) and (x-u)**2 + (y-v)**2 <= radius**2
                   for col in (a, a-1, a+1) for row in (b, b-1, b+1)
                   for j, u, v in grid.get((col, row), ())):
            result.append(i)
    return result

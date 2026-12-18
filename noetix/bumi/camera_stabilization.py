"""Causal display-only EIS: background flow and optional calibrated gyro."""
import math
from collections import deque

import cv2
import numpy as np

if __package__:
    from .camera_specs import intrinsic_matrix
    from .camera_translation import fit_depth_translation
else:  # Flat /work modules in the Bumi image.
    from camera_specs import intrinsic_matrix
    from camera_translation import fit_depth_translation


def _gyro_rotation(samples, begin, end):
    """Return image rotation and status, extrapolating at most 50 ms."""
    if not 0 < end-begin <= 0.5 or begin < samples[0][0]:
        return None, "outside_history"
    if end > samples[-1][0]+0.05:
        return None, "late_sample"
    stamps, rates = zip(*samples)
    times = np.asarray(stamps)
    window = slice(np.searchsorted(times, begin, side="right")-1,
                   np.searchsorted(times, end, side="left")+1)
    times = times[window]
    if np.any(np.diff(times) > .1):
        return None, "sample_gap"
    rates = np.asarray(rates[window])
    knots = np.r_[begin, times[(times > begin) & (times < end)], end]
    omega = np.column_stack([np.interp(knots, times, rates[:, axis]) for axis in range(3)])
    rotation = np.eye(3)
    for index, dt in enumerate(np.diff(knots)):
        # Gyro is camera motion; image rays rotate in the opposite direction.
        delta = -0.5*(omega[index]+omega[index+1])*dt
        rotation = cv2.Rodrigues(delta)[0] @ rotation
    return rotation, "available"


class CameraStabilizer:
    """Smooth camera motion within a fixed crop, leaving the RGB-D path untouched."""

    _ZOOM = 1.0 / 0.88  # Six percent per edge; finite compensation budget.
    _STATE_ZOOM = 1.0 / 0.76  # Remember clipped footfalls without following them.
    _SMOOTHING_S = 0.35
    _VERTICAL_SMOOTHING_S = 0.65
    _PAN_WINDOW_S = 1.

    def __init__(self, intrinsics=None, *, imu_time_offset_s=0.0):
        # CameraMotion validates, orders and rotates samples before handing them off.
        self.gyro, self.body_gyro = deque(maxlen=256), deque(maxlen=32)
        self._offset = imu_time_offset_s
        self._intrinsics = intrinsics or {}
        self._previous = self._previous_depth = self._shape = None
        self._stamp = self._capture_stamp = self._imu_stamp = None
        self._window = None
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self._imu_recent = deque(maxlen=60)
        self._pan_history = deque(maxlen=60)
        self.status = {"mode": "rgb"}

    def reset_camera_gyro(self):
        """A camera IMU fault must not interrupt body or visual tracking."""
        self.gyro.clear()
        self._last_gyro_support = -math.inf

    def _prepare_camera(self, shape, ratio):
        self._shape = shape
        self._correction = self._rotation = np.eye(3)
        self._zoom, self._quiet_s = 1., 0.
        self._crop_limited = False
        self._last_gyro_support = -math.inf
        self._imu_recent.clear()
        self._pan_history.clear()
        h, w = shape
        intr = self._intrinsics
        matrix = intrinsic_matrix(intr)
        try:
            coeffs = np.asarray(intr.get("coeffs", [0.]*5), dtype=float)
            valid_coeffs = coeffs.shape == (5,) and np.isfinite(coeffs).all()
        except (TypeError, ValueError):
            coeffs, valid_coeffs = np.zeros(5), False
        self._lens_model = str(intr.get("model", "none")).rsplit(".", 1)[-1]
        distorted = valid_coeffs and np.any(np.abs(coeffs) > 1e-9)
        self._calibrated_k = (
            matrix is not None and intr.get("width") == w and intr.get("height") == h
            and valid_coeffs
            and ((not distorted and self._lens_model == "none") or self._lens_model in
                 ("brown_conrady", "inverse_brown_conrady", "modified_brown_conrady")))
        self._distortion = coeffs if self._calibrated_k and distorted else None
        self._center = np.array([(w-1)/2, (h-1)/2])
        # Without calibration only pixel-plane roll is usable.
        self._k = (np.reshape(matrix, (3, 3)) if self._calibrated_k else
                   np.array([[1., 0., self._center[0]], [0., 1., self._center[1]], [0., 0., 1.]]))
        self._ki = np.linalg.inv(self._k)
        downsample = np.diag([ratio, ratio, 1.])
        downsample[:2, 2] = (ratio-1)/2
        self._tracking_k = downsample @ self._k
        self._tracking_ki = np.linalg.inv(self._tracking_k)
        self._corners = np.array([[0., 0.], [w-1, 0], [0, h-1], [w-1, h-1]])
        # Display zoom stays fixed from the first correction until a visual reset.
        self._crop = np.diag([self._ZOOM, self._ZOOM, 1.])
        self._crop[:2, 2] = (1-self._ZOOM)*self._center
        # Cubic interpolation needs two source pixels, without invented borders.
        self._planes = np.array([[1, 0, -2], [-1, 0, w-3], [0, 1, -2],
                                 [0, -1, h-3], [0, 0, 1.]])
        self._edges, self._lens_grid, self._rest_grid = {}, None, None
        self._render_key = self._render_map = self._crop_map = None
        if self._distortion is not None:
            # Distorted borders need more than the four corners.
            x, y = np.arange(w), np.arange(h)
            self._border = np.vstack((np.c_[x, x*0], np.c_[x, x*0+h-1], np.c_[y*0, y], np.c_[y*0+w-1, y]))

    @staticmethod
    def _project(matrix, points):
        rays = np.c_[points, np.ones(len(points))] @ matrix.T
        return rays[:, :2]/rays[:, 2:]

    def _undistort(self, points, k=None):
        k = self._k if k is None else k
        points = np.asarray(points, dtype=np.float64)
        if self._lens_model == "brown_conrady":
            return cv2.undistortPointsIter(
                points.reshape(-1, 1, 2), k, self._distortion, None, k,
                (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 20, 1e-9)).reshape(-1, 2)
        # SDK inverse Brown uses tangential terms after radial scaling. Numerically
        # invert that exact forward model; OpenCV's standard Brown differs.
        original = (points-k[:2, 2])/np.diag(k)[:2]
        x, y = original.T
        k1, k2, p1, p2, k3 = self._distortion
        for _ in range(20):
            r2 = x*x+y*y
            radial = 1+r2*(k1+r2*(k2+r2*k3))
            xq, yq = x*radial, y*radial
            x = (original[:, 0]-2*p1*xq*yq-p2*(r2+2*xq*xq))/radial
            y = (original[:, 1]-p1*(r2+2*yq*yq)-2*p2*xq*yq)/radial
        return np.column_stack((x, y))*np.diag(k)[:2]+k[:2, 2]

    def _distort(self, points, *, dtype=np.float64):
        """SDK Brown projection. Only the OpenCV render grid uses float32."""
        points = np.asarray(points, dtype=dtype)
        k = np.asarray(self._k, dtype=dtype)
        fx, fy, cx, cy = k[0, 0], k[1, 1], k[0, 2], k[1, 2]
        x = (points[:, 0]-cx)/fx
        y = (points[:, 1]-cy)/fy
        r2 = x*x+y*y
        k1, k2, p1, p2, k3 = np.asarray(self._distortion, dtype=dtype)
        radial = 1+r2*(k1+r2*(k2+r2*k3))
        tx, ty = (x, y) if self._lens_model == "brown_conrady" else (x*radial, y*radial)
        return np.column_stack(((x*radial+2*p1*tx*ty+p2*(r2+2*tx*tx))*fx+cx,
                                (y*radial+p1*(r2+2*ty*ty)+2*p2*tx*ty)*fy+cy))

    def _crop_pixels(self, pixels, zoom=_ZOOM):
        return self._center+(pixels-self._center)/zoom

    def _render(self, color, matrix):
        self._map_cached = False
        if np.array_equal(matrix, np.eye(3)):
            self._render_path = "passthrough"
            return color
        h, w = color.shape[:2]
        # Cache maps only. Every new image is sampled exactly once.
        if np.array_equal(matrix, self._crop):
            self._render_path = "crop"
            self._map_cached = self._crop_map is not None
            if not self._map_cached:
                pixels = np.stack(np.indices((h, w), dtype=np.float32)[::-1], axis=-1)
                self._crop_map = self._crop_pixels(pixels).astype(np.float32)
            return cv2.remap(color, self._crop_map, None, cv2.INTER_CUBIC)
        if self._distortion is None:
            self._render_path = "perspective"
            return cv2.warpPerspective(color, matrix, (w, h), flags=cv2.INTER_CUBIC)
        self._render_path = "lens_remap"
        key = matrix.tobytes()
        if key == self._render_key:
            self._map_cached = True
            return cv2.remap(color, self._render_map, None, cv2.INTER_CUBIC)
        step = 8
        if self._lens_grid is None:
            # Half-pixel alignment makes resize reproduce affine maps at the edges.
            gh, gw = math.ceil(h/step)+2, math.ceil(w/step)+2
            y, x = (np.indices((gh, gw))-.5)*step-.5
            pixels = self._crop_pixels(np.c_[x.ravel(), y.ravel()])
            self._lens_grid = self._undistort(pixels).astype(np.float32).reshape(gh, gw, 2)
        gh, gw = self._lens_grid.shape[:2]
        projected = cv2.perspectiveTransform(self._lens_grid, np.linalg.inv(matrix) @ self._crop)
        grid = self._distort(projected.reshape(-1, 2), dtype=np.float32).reshape(gh, gw, 2)
        source = cv2.resize(grid, (gw*step, gh*step))[step:step+h, step:step+w].copy()
        np.clip(source[:, :, 0], 2., w-3., out=source[:, :, 0])
        np.clip(source[:, :, 1], 2., h-3., out=source[:, :, 1])
        self._render_key, self._render_map = key, source
        return cv2.remap(color, source, None, cv2.INTER_CUBIC)

    def _features(self):
        h, w = self._previous.shape
        mask = None
        depth = self._previous_depth
        valid = depth > 0 if depth is not None else None
        if valid is not None and np.count_nonzero(valid) > .2*depth.size:
            # Reject near objects and the LK window around them, not isolated depth holes.
            threshold = .98*np.percentile(depth[valid], 35)
            far = cv2.medianBlur(depth, 3) >= threshold
            mask = cv2.erode(far.astype(np.uint8)*255, np.ones((23, 23), np.uint8))
            mask[~valid] = 0
        self._masked = mask is not None
        points = []
        for row, col in np.ndindex(3, 4):
            x, y = col*w//4, row*h//3
            ys, xs = slice(y, (row+1)*h//3), slice(x, (col+1)*w//4)
            found = cv2.goodFeaturesToTrack(
                self._previous[ys, xs], maxCorners=20, qualityLevel=0.01,
                minDistance=6, mask=None if mask is None else mask[ys, xs])
            if found is not None:
                points.append(found + np.float32([x, y]))
        if len(points) == 12 and min(map(len, points)) >= 12:
            points = [cell[:12] for cell in points]
        enough = sum(map(len, points)) >= 20
        self._depth_used = self._masked and enough
        if not self._masked and not enough:
            return cv2.goodFeaturesToTrack(self._previous, 150, .01, 8)
        return np.concatenate(points) if points else None

    @staticmethod
    def _supported(points, accepted, shape):
        return (bool(accepted.sum() >= max(10, 0.4*len(points)))
                and np.all(np.ptp(points[accepted], axis=0) >= np.array(shape[::-1])*0.35))

    def _motion(self, gray, ratio, capture_stamp):
        points = self._features()
        if points is None or len(points) < 10:
            return None
        current, valid, _ = cv2.calcOpticalFlowPyrLK(
            self._previous, gray, points, None, winSize=(21, 21), maxLevel=3)
        if current is None or valid is None:
            return None
        back, back_valid, _ = cv2.calcOpticalFlowPyrLK(
            gray, self._previous, current, None, winSize=(21, 21), maxLevel=3)
        if back is None or back_valid is None:
            return None
        good = ((valid.ravel() != 0) & (back_valid.ravel() != 0)
                & (np.linalg.norm(back-points, axis=2).ravel() < 1.5)
                & np.isfinite(current).all(axis=(1, 2)))
        old, new = points[good, 0], current[good, 0]
        if len(old) < 10:
            return None
        depth_pixels = old  # Registered depth is in the distorted RGB grid.
        if self._distortion is not None:
            old, new = self._undistort(old, self._tracking_k), self._undistort(new, self._tracking_k)
        affine, inliers = cv2.estimateAffinePartial2D(
            old, new, method=cv2.RANSAC, ransacReprojThreshold=1.5)
        if affine is None or inliers is None or not np.isfinite(affine).all():
            return None
        accepted = inliers.ravel() != 0
        if not self._supported(old, accepted, gray.shape):
            return None
        angle = math.atan2(affine[1, 0], affine[0, 0])
        center = (np.array(gray.shape[::-1])-1)/2
        shift = affine[:, :2] @ center + affine[:, 2]-center
        if (not 0.95 <= math.hypot(affine[0, 0], affine[1, 0]) <= 1.05
                or abs(angle) > math.radians(10) or np.linalg.norm(shift) > min(gray.shape)*0.2):
            return None
        if self._gyro_step is not None or self._body_step is not None:
            match = self._check_gyro(old, new, accepted, affine, depth_pixels, capture_stamp)
            if match is not None:
                return match[0]/ratio, match[1]
        rotation = cv2.Rodrigues(np.array([0., 0., angle]))[0]
        full_center = self._center[None]
        residual = shift/ratio - (self._project(self._k @ rotation @ self._ki, full_center)[0]
                                   - full_center[0])
        return residual, rotation

    def _check_gyro(self, old, new, accepted, affine, pixels, stamp):
        # Score both rotations on exactly the same background tracks. Remove
        # median translation so lateral steps do not look like camera yaw.
        def error(values, center=True):
            values = values[accepted]
            if center:
                values = values-np.median(values, axis=0)
            return np.median(np.linalg.norm(values, axis=1))

        k, ki = self._tracking_k, self._tracking_ki
        flow = new-old
        size, baseline = error(flow, False), error(flow)
        best, motion = math.inf, None
        for source, rot in (("d435i", self._gyro_step), ("body", self._body_step)):
            if rot is None:
                continue
            body = source == "body"
            predicted = self._project(k @ rot @ ki, old)
            angular, residual = predicted-old, new-predicted
            gyro = error(angular, False)
            if body and min(size, gyro) <= .15:
                continue
            forward = error(residual)
            # The controller timestamps SDK reads, not exposures. Prefer D435i
            # on ties; switch only for a measurable gain in tracking pixels.
            if body and forward+.05 >= best:
                continue
            magnitude = error(residual, False) <= size and not (size < .15 < gyro)
            shape = error(angular)
            alternative = min(baseline, error(new-self._project(k @ rot.T @ ki, old)))
            strong = shape > .08 and forward < .65*alternative and alternative-forward > .05
            if body and not (strong and magnitude):
                continue
            agrees = magnitude and shape > .025 and forward < .8*alternative and alternative-forward > .025
            support = None
            if not (strong or agrees) and gyro > .15 and self._previous_depth is not None:
                support = self._depth_support(old, new, pixels, affine, rot)
            depth = support is not None
            recent = 0 <= stamp-self._last_gyro_support <= .15
            if not depth and (strong or agrees or (recent and magnitude and forward <= alternative)):
                offset = np.median(residual[accepted], axis=0)
                support = accepted & (np.linalg.norm(residual-offset, axis=1) < 1.5)
            if support is None or not self._supported(old, support, self._previous.shape):
                if not body and forward > alternative+.025:
                    self._last_gyro_support = -math.inf
                continue
            best, motion = forward, (np.median(residual[support], axis=0), rot)
            self._source, self._depth_motion = source, depth
            if body:
                self._last_gyro_support = -math.inf
            elif gyro > .15 and (strong or depth):
                self._last_gyro_support = stamp
        return motion

    def _depth_support(self, old, new, pixels, affine, rotation):
        # Sample depth in the original, distorted RGB grid.
        x, y = np.rint(pixels).astype(int).T
        h, w = self._previous_depth.shape
        inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
        depths = np.zeros(len(old))
        depths[inside] = self._previous_depth[y[inside], x[inside]]
        reference = np.linalg.norm(new-(old @ affine[:, :2].T+affine[:, 2]), axis=1)
        fit = fit_depth_translation(old, new, depths, self._tracking_k, rotation, reference_errors=reference)
        return fit["inliers"] if fit else None

    def _translation(self, gray, ratio):
        # Global phase cannot distinguish near foreground or undo lens distortion.
        if self._masked or self._distortion is not None:
            return None
        if min(self._previous.std(), gray.std()) < 5:
            return None
        if self._window is None or self._window.shape != gray.shape:
            self._window = cv2.createHanningWindow(gray.shape[::-1], cv2.CV_32F)
        before, current = self._previous.astype(np.float32), gray.astype(np.float32)
        shift, response = cv2.phaseCorrelate(before.copy(), current.copy(), self._window)
        if (response < 0.35 or not np.isfinite(shift).all()
                or np.linalg.norm(shift) > min(gray.shape)*0.2):
            return None
        h, w = gray.shape
        mx, my = math.ceil(abs(shift[0]))+2, math.ceil(abs(shift[1]))+2
        if mx >= w//3 or my >= h//3:
            return None
        aligned = cv2.warpAffine(before, np.float32([[1, 0, shift[0]], [0, 1, shift[1]]]), (w, h))
        supported = 0
        for ys in (slice(my, h//3), slice(2*h//3, h-my)):
            for xs in (slice(mx, w//3), slice(2*w//3, w-mx)):
                a, b, target = before[ys, xs], aligned[ys, xs], current[ys, xs]
                supported += (min(a.std(), target.std()) > 5
                              and np.abs(b-target).mean() <= 0.8*np.abs(a-target).mean()+2)
        return (np.asarray(shift)/ratio, np.eye(3)) if supported >= 3 else None

    def _matrix(self, rotation, shift):
        matrix = self._k @ rotation @ self._ki
        matrix[:2] += shift[:, None]*matrix[2]
        return matrix

    def _bounded_transform(self, rotation, shift):
        requested = self._matrix(rotation, shift)
        if self._zoom == 1:
            if np.max(np.abs(self._project(requested, self._corners)-self._corners)) <= 0.25:
                identity = np.eye(3)
                return identity, identity, identity
            self._zoom = self._ZOOM

        def fits(inverse, translation, zoom):
            if zoom not in self._edges:
                distorted = self._distortion is not None
                edge = self._crop_pixels(self._border if distorted else self._corners, zoom)
                self._edges[zoom] = self._undistort(edge) if distorted else edge
            edge = self._edges[zoom]-translation
            if self._distortion is not None:
                rays = np.c_[edge, np.ones(len(edge))] @ inverse.T
                if not np.all(rays[:, 2] > 1e-7):
                    return False
                source = self._distort(rays[:, :2]/rays[:, 2:])
                return (np.isfinite(source).all() and np.all(source >= 2)
                        and np.all(source <= [self._shape[1]-3, self._shape[0]-3]))
            rays = edge @ inverse[:, :2].T + inverse[:, 2]
            return np.all(rays @ self._planes.T >= 1e-7)

        full_inverse = self._k @ rotation.T @ self._ki
        self._crop_limited = not fits(full_inverse, shift, self._zoom)
        # With straight edges the smaller state rectangle is contained in the display crop.
        if not self._crop_limited and self._distortion is None:
            return self._crop @ requested, requested, rotation
        requested_center = self._project(requested, self._center[None])[0]

        def fraction(allowed):
            low, high = 0., 1.
            for _ in range(12):
                mid = (low+high)/2
                if allowed(mid):
                    low = mid
                else:
                    high = mid
            return low

        def bounded(zoom, prefer_rotation=False):
            # Preserve roll during a clipped vertical step. State has a wider budget.
            if prefer_rotation and fits(full_inverse, np.zeros(2), zoom):
                reduced, translation = rotation, np.zeros(2)
            else:
                angles = cv2.Rodrigues(rotation)[0].ravel()
                scale = fraction(lambda t: fits(self._k @ cv2.Rodrigues(-angles*t)[0] @ self._ki, shift*t, zoom))
                reduced, translation = cv2.Rodrigues(angles*scale)[0], shift*scale
            inverse = self._k @ reduced.T @ self._ki
            target = requested_center-self._project(self._k @ reduced @ self._ki, self._center[None])[0]
            # Roll couples both axes. Pinning X first can cancel Y entirely at
            # a side edge. Project onto the violated source edge instead.
            if self._distortion is None:
                planes = self._planes @ inverse
                normals = planes[:, :2]
                # For every cropped corner p, normal @ (p - shift) + c >= 0.
                limits = (self._edges[zoom] @ normals.T).min(0) + planes[:, 2] - 1e-6
                for _ in range(4):
                    excess = normals @ target-limits
                    i = excess.argmax()
                    if excess[i] <= 0:
                        return self._matrix(reduced, target), reduced
                    n = normals[i]
                    target -= n*(excess[i]/max(n @ n, 1e-15))

            # For curved edges or a tight corner, grow both axes together
            # from the safe position, stopping each at its requested offset.
            delta = target-translation
            span = self._center*np.max(np.abs(delta)/self._center)

            def candidate(t):
                return translation+np.clip(delta, -span*t, span*t)

            scale = fraction(lambda t: fits(inverse, candidate(t), zoom))
            return self._matrix(reduced, candidate(scale)), reduced

        display = requested
        if self._crop_limited:
            display, _ = bounded(self._zoom, prefer_rotation=True)
        correction, state_rotation = requested, rotation
        if not fits(full_inverse, shift, self._STATE_ZOOM):
            correction, state_rotation = bounded(self._STATE_ZOOM)
        return self._crop @ display, correction, state_rotation

    def _pan_release(self, dx, correction, dt):
        """Follow sustained horizontal motion without spending the whole crop."""
        if dt > .15 or self._quiet_s >= .1:
            self._pan_history.clear()
            return 0.
        self._pan_history.append((dt, dx))
        duration = sum(interval for interval, _ in self._pan_history)
        window = self._PAN_WINDOW_S
        while duration-self._pan_history[0][0] >= window-1e-9:
            duration -= self._pan_history.popleft()[0]
        net = sum(x for _, x in self._pan_history)
        travel = sum(abs(x) for _, x in self._pan_history)
        # Count only the in-window fraction of the oldest capture interval.
        if duration > window:
            interval, first = self._pan_history[0]
            excess = first*(duration-window)/interval
            net -= excess
            travel -= abs(excess)
        # Never release correction in the wrong direction after a reversal.
        if net*dx < 0 and net*correction >= 0:
            self._pan_history.clear()
        if (duration < .125 or abs(net) < .55*travel or abs(dx) < .15
                or net*correction >= 0 or net*dx <= 0):
            return 0.
        margin = self._center[0]*(1-1/self._ZOOM)-2
        if margin <= 0 or abs(net) <= 1.1*margin:
            return 0.
        gain = min(1., (abs(net)-1.1*margin)/(.3*margin))
        speed = abs(net)/max(.25, min(duration, window))
        # Reserve more crop for footfalls when the turn would traverse the
        # margin twice in one smoothing interval.
        deadband = margin/(2*self._SMOOTHING_S)
        if speed > 4*deadband:
            deadband *= max(.5, 4*deadband/speed)
        release = min(2*abs(dx), gain*max(0., speed-deadband)*dt)
        return min(1., release/abs(correction))

    def _filter(self, motion, dt, *, tracked, observed_gyro):
        displacement, step_rotation = motion
        step = self._matrix(step_rotation, displacement)
        prior = self._correction @ np.linalg.inv(step)
        rotation = self._rotation @ step_rotation.T
        center = self._center[None]
        target = self._project(prior, center)[0]
        shift = target-self._project(self._k @ rotation @ self._ki, center)[0]
        decay_dt = dt
        if self._source == "body":
            # Smooth verified sway more near the centre. Restore normal pan
            # response as any corner consumes the available crop.
            travel = np.max(np.abs((self._project(prior, self._corners)-self._corners)/self._center))
            decay_dt *= .5 + .5*min(1., travel/(1-1/self._ZOOM))
        keep = math.exp(-decay_dt/self._SMOOTHING_S)
        vertical = math.exp(-decay_dt/self._VERTICAL_SMOOTHING_S)
        angles = cv2.Rodrigues(rotation)[0].ravel()*[vertical, keep, keep]
        release = 0.
        if tracked:
            corners = self._corners
            quiet = np.max(np.linalg.norm(self._project(step, corners)-corners, axis=1)) < 0.15
            if quiet and observed_gyro is not None:
                angular_flow = self._project(self._k @ observed_gyro @ self._ki, corners)-corners
                quiet = np.max(np.linalg.norm(angular_flow, axis=1)) < 0.15
            self._quiet_s = self._quiet_s+dt if quiet else 0.
            dx = self._project(step, center)[0, 0]-center[0, 0]
            release = self._pan_release(dx, target[0]-center[0, 0], dt)
        else:
            self._quiet_s = 0.
            self._pan_history.clear()
        self._pan_follow = release > 0.
        angles[1] *= 1-release
        shift[0] *= 1-release
        return self._bounded_transform(cv2.Rodrigues(angles)[0], shift*[keep, vertical])

    def _rest_matrix(self, matrix):
        """Snap subpixel corrections to the cache only after verified rest."""
        if self._quiet_s < 0.25 or self._zoom == 1.:
            return matrix
        if self._rest_grid is None:
            h, w = self._shape
            y, x = np.meshgrid(np.linspace(0, h-1, 7), np.linspace(0, w-1, 9))
            pixels = np.column_stack((x.ravel(), y.ravel()))
            if self._distortion is not None:
                pixels = np.concatenate((pixels, self._border))
            crop_pixels = self._crop_pixels(pixels)
            rays = self._undistort(crop_pixels) if self._distortion is not None else pixels
            self._rest_grid = crop_pixels, rays
        crop_pixels, rays = self._rest_grid
        if self._distortion is None:
            source = self._project(np.linalg.inv(matrix), rays)
        else:
            source = self._distort(self._project(np.linalg.inv(matrix) @ self._crop, rays))
        if np.max(np.linalg.norm(source-crop_pixels, axis=1)) < 0.05:
            return self._crop
        return matrix

    def process(self, color, depth, stamp, *, capture_stamp=None, imu_stamp=None):
        """Return same-sized BGR preview, leaving input RGB-D untouched."""
        h, w = color.shape[:2]
        ratio = min(1., 320./w)
        gray = cv2.resize(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY),
                          (round(w*ratio), round(h*ratio)), interpolation=cv2.INTER_AREA)
        gray = self._clahe.apply(gray)
        capture_stamp = stamp if capture_stamp is None else capture_stamp
        # Only gyro integration uses the corrected exposure time.
        imu_stamp = capture_stamp if imu_stamp is None else imu_stamp
        dt = stamp-self._stamp if self._stamp is not None else 0
        capture_dt = capture_stamp-self._capture_stamp if self._capture_stamp is not None else 0
        continuous = (self._previous is not None and self._shape == (h, w)
                      and 0 < dt <= 0.5 and 0 < capture_dt <= 0.5)
        if ((self._capture_stamp is not None and not capture_dt > 0)
                or (self._imu_stamp is not None and not 0 < imu_stamp-self._imu_stamp <= .5)):
            self.reset_camera_gyro()
            self.body_gyro.clear()
            self._imu_stamp = None
        self._source = "none"
        self._gyro_step = self._body_step = None
        self._depth_used = self._depth_motion = False
        has_gyro = bool(self.gyro or self.body_gyro)
        motion, model = None, "none"
        imu_frame = "no_history" if has_gyro else "no_samples"
        if not continuous:
            self._prepare_camera((h, w), ratio)
        else:
            if has_gyro and not self._calibrated_k:
                imu_frame = "no_intrinsics"
            elif self._imu_stamp is not None:
                if self.body_gyro:
                    self._body_step, imu_frame = _gyro_rotation(self.body_gyro, self._imu_stamp, imu_stamp)
                if self.gyro:
                    self._gyro_step, imu_frame = _gyro_rotation(
                        self.gyro, self._imu_stamp-self._offset, imu_stamp-self._offset)
            try:
                motion = self._motion(gray, ratio, capture_stamp)
                if motion is not None:
                    model = "depth_gyro_flow" if self._depth_motion else "background_flow"
                elif (self._gyro_step is not None
                      and 0 <= capture_stamp-self._last_gyro_support <= 0.15):
                    self._source = "d435i"
                    motion = np.zeros(2), self._gyro_step
                    model = "gyro_bridge"
                else:
                    motion = self._translation(gray, ratio)
                    if motion is not None:
                        model = "phase_correlation"
            except cv2.error:
                motion = None
                self._source = "none"
            if self._source != "none":
                imu_frame = "used"
            elif self._gyro_step is not None or self._body_step is not None:
                imu_frame = "visual_rejected"
            self._imu_recent.append(self._source)
        if motion is None:
            motion = np.zeros(2), np.eye(3)  # Ease out compensation during a short dropout.
        matrix, self._correction, self._rotation = self._filter(
            motion, capture_dt if continuous else 1/30,
            tracked=model in ("background_flow", "depth_gyro_flow"), observed_gyro=self._gyro_step)
        matrix = self._rest_matrix(matrix)
        output = self._render(color, matrix)
        self._previous, self._stamp, self._capture_stamp = gray, stamp, capture_stamp
        self._imu_stamp = imu_stamp
        self._previous_depth = (cv2.resize(depth, gray.shape[::-1], interpolation=cv2.INTER_NEAREST)
                                if depth is not None and depth.shape == (h, w) else None)
        mode = ("rgbd" if self._depth_used else "rgb") + ("_imu" if self._source != "none" else "")
        sync = {"d435i": "sensor_clock", "body": "read_completion", "none": "disabled"}
        body, camera = self._imu_recent.count("body"), self._imu_recent.count("d435i")
        self.status = dict(mode=mode, imu_frame=imu_frame, imu_source=self._source, imu_sync=sync[self._source],
                           imu_clock="read_completion" if self._source == "body" else "sdk_default",
                           imu_offset_ms=round(1000*self._offset, 1) if self._source == "d435i" else 0.,
                           gyro_geometry=self._calibrated_k, body_used_frames=body, d435i_used_frames=camera,
                           imu_used_pct=round(100*(body+camera)/max(1, len(self._imu_recent))),
                           zoom=round(self._zoom, 3), crop_limited=self._crop_limited, pan_follow=self._pan_follow,
                           motion_model=model, lens_model=self._lens_model, depth_motion=self._depth_motion,
                           render_path=self._render_path, render_map_cached=self._map_cached)
        return output

"""Causal display-only EIS: background flow and optional calibrated gyro."""
from __future__ import annotations

import math
from collections import deque

import cv2
import numpy as np

try:
    from .visual_odometry_contract import finite, quat_matrix
    from .camera_translation import fit_depth_translation
except ImportError:  # Flat /work modules in the Bumi image.
    from visual_odometry_contract import finite, quat_matrix
    from camera_translation import fit_depth_translation


_GYRO_MAX_GAP_S = 0.1


class GyroBuffer:
    """Body gyro in optical axes; default mount is nominal, not measured.

    camera_to_body is xyzw. Positive offset means image timestamps are later
    than gyro timestamps, matching virtualgimbal_ros's offset_time convention.
    """

    def __init__(self, camera_to_body=None, imu_time_offset_s=0.0):
        q = finite(camera_to_body if camera_to_body is not None else [-0.5, 0.5, -0.5, 0.5], 4)
        norm = math.hypot(*q)
        if norm < 1e-6:
            raise ValueError("camera_to_body must be a nonzero xyzw quaternion")
        self._body_to_camera = np.array(quat_matrix([v/norm for v in q])).T
        self.offset = float(imu_time_offset_s)
        if not math.isfinite(self.offset) or abs(self.offset) > 1:
            raise ValueError("imu_time_offset_s must be finite and within one second")
        self.samples = deque(maxlen=256)
        self.rotation_status = "no_samples"

    def add(self, stamp, angular_velocity):
        try:
            values = np.asarray(angular_velocity, dtype=float)
            stamp = float(stamp)
        except (TypeError, ValueError):
            return False
        if (values.shape != (3,) or not np.isfinite(values).all()
                or not math.isfinite(stamp) or np.linalg.norm(values) > 30
                or (self.samples and stamp <= self.samples[-1][0])):
            return False
        self.samples.append((stamp, self._body_to_camera @ values))
        return True

    def rotation(self, begin, end):
        """Previous-image to current-image rotation; extrapolate at most 50 ms."""
        begin, end = begin - self.offset, end - self.offset
        if not self.samples:
            self.rotation_status = "no_samples"
            return None
        if not 0 < end-begin <= 0.5 or begin < self.samples[0][0]:
            self.rotation_status = "outside_history"
            return None
        if end > self.samples[-1][0]+0.05:
            self.rotation_status = "late_sample"
            return None
        stamps, rates = zip(*self.samples)
        times = np.asarray(stamps)
        window = slice(np.searchsorted(times, begin, side="right")-1,
                       np.searchsorted(times, end, side="left")+1)
        times = times[window]
        if np.any(np.diff(times) > _GYRO_MAX_GAP_S):
            self.rotation_status = "sample_gap"
            return None
        rates = np.asarray(rates[window])
        knots = np.r_[begin, times[(times > begin) & (times < end)], end]
        omega = np.column_stack([np.interp(knots, times, rates[:, axis]) for axis in range(3)])
        rotation = np.eye(3)
        for index, dt in enumerate(np.diff(knots)):
            # Gyro is camera motion; image rays rotate in the opposite direction.
            delta = -0.5*(omega[index]+omega[index+1])*dt
            rotation = cv2.Rodrigues(delta)[0] @ rotation
        self.rotation_status = "available"
        return rotation


class CameraStabilizer:
    """Smooth XY/roll with one fixed crop after motion starts, until reset.

    Depth selects background features and checks gyro/translation geometry.
    Calibrated gyro can add XYZ rotation.
    No persistent 3D map, online calibration, frame queue or image blending.
    """

    _ZOOM = 1.0 / 0.88  # Six percent per edge; finite compensation budget.
    _STATE_ZOOM = 1.0 / 0.76  # Remember clipped footfalls without following them.
    _SMOOTHING_S = 0.35
    _VERTICAL_SMOOTHING_S = 0.65
    _PAN_WINDOW_S = 1.

    def __init__(self, intrinsics=None, *, camera_to_body=None,
                 imu_time_offset_s=0.0, imu_calibrated=False, imu_auto_sync=True):
        self.gyro = GyroBuffer(camera_to_body, imu_time_offset_s)
        self.imu_calibrated = imu_calibrated is True
        self._imu_source = "body"
        # Accept imu_auto_sync for existing configs; timing/mount need measurement.
        self._intrinsics = intrinsics or {}
        self._calibrated_k = False
        self._previous = self._previous_depth = self._shape = None
        self._stamp = self._capture_stamp = self._imu_stamp = None
        self._window = None
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self._reset()
        self.status = {"mode": "rgb", "imu_calibrated": self.imu_calibrated}

    def _reset(self):
        self._correction = self._rotation = np.eye(3)
        self._zoom = 1.0
        self._crop_limited = self._depth_used = False
        self._background_mask = None
        self._accepted_gyro = self._gyro_step = None
        self._last_gyro_support = -math.inf
        self._imu_recent = deque(maxlen=60)
        self._pan_history = deque(maxlen=60)
        self._pan_follow = False
        self._quiet_s = 0.
        self._render_key = self._render_map = None
        self._crop_map = None
        self._render_path = "passthrough"
        self._map_cached = False
        self._depth_motion = False

    def add_imu(self, data):
        if self._imu_source == "d435i":
            return False  # Never mix controller-clock/body-axis data with camera data.
        return self._add_sample(data)

    def reset_imu(self):
        """Discard inertial history without changing the visual path or crop."""
        self.gyro.samples.clear()
        self.gyro.rotation_status = "no_samples"
        self._imu_stamp = None
        self._accepted_gyro = self._gyro_step = None
        self._last_gyro_support = -math.inf
        self._imu_recent.clear()

    def _add_sample(self, data):
        try:
            stamp = data["stamp_ns"]
            return (type(stamp) is int and stamp > 0
                    and self.gyro.add(stamp / 1e9, data["angular_vel"]))
        except (KeyError, TypeError, ValueError):
            return False

    def add_camera_imu(self, samples):
        """Accept SDK-extrinsics-transformed optical rates in the image clock.

        The camera adapter supplies rad/s and matching sensor timestamps. This
        enables only visually checked gyro use, not unbounded inertial tracking.
        """
        if self._imu_source != "d435i":
            self.gyro = GyroBuffer([0, 0, 0, 1], self.gyro.offset)
            self._imu_source = "d435i"
            self.imu_calibrated = True
            self._last_gyro_support = -math.inf
        return sum(bool(self._add_sample(sample)) for sample in samples)

    def needs_preview_imu(self, capture_stamp):
        """Never delay video for the slow, receipt-timestamped controller IMU."""
        return False

    @staticmethod
    def _tracking_scale(width):
        return min(1., 320./width)

    def _prepare_camera(self, shape):
        h, w = shape
        intr = self._intrinsics
        fx, fy, cx, cy = (intr.get(key) for key in ("fx", "fy", "ppx", "ppy"))
        try:
            coeffs = np.asarray(intr.get("coeffs", [0.]*5), dtype=float)
            valid_coeffs = coeffs.shape == (5,) and np.isfinite(coeffs).all()
        except (TypeError, ValueError):
            coeffs, valid_coeffs = np.zeros(5), False
        self._lens_model = str(intr.get("model", "none")).rsplit(".", 1)[-1]
        distorted = valid_coeffs and np.any(np.abs(coeffs) > 1e-9)
        self._calibrated_k = (
            all(isinstance(v, (float, int)) and not isinstance(v, bool)
                and math.isfinite(v) for v in (fx, fy, cx, cy))
            and fx > 0 and fy > 0
            and intr.get("width") == w and intr.get("height") == h
            and valid_coeffs
            and ((not distorted and self._lens_model == "none") or self._lens_model in
                 ("brown_conrady", "inverse_brown_conrady", "modified_brown_conrady")))
        self._distortion = coeffs if self._calibrated_k and distorted else None
        if not self._calibrated_k:
            # Pixel-plane roll only; never use guessed focal lengths for gyro.
            fx, fy, cx, cy = 1., 1., (w-1)/2, (h-1)/2
        self._k = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]])
        self._ki = np.linalg.inv(self._k)
        ratio = self._tracking_scale(w)
        downsample = np.diag([ratio, ratio, 1.])
        downsample[:2, 2] = (ratio-1)/2
        self._tracking_k = downsample @ self._k
        self._tracking_ki = np.linalg.inv(self._tracking_k)
        self._center = np.array([(w-1)/2, (h-1)/2, 1.])
        self._corners = np.array([[0, 0, 1], [w-1, 0, 1],
                                  [0, h-1, 1], [w-1, h-1, 1.]])
        self._corner_offsets = self._corners-self._center
        # Cubic interpolation needs two source pixels, without invented borders.
        self._planes = np.array([[1, 0, -2], [-1, 0, w-3], [0, 1, -2],
                                 [0, -1, h-3], [0, 0, 1.]])
        self._lens_edges, self._lens_grid = {}, None
        self._rest_grid = None
        self._render_key = self._render_map = self._crop_map = None
        if self._distortion is not None:
            # Every border pixel is checked: a distorted edge need not be a line.
            self._border = np.concatenate((
                np.c_[np.arange(w), np.zeros(w)], np.c_[np.arange(w), np.full(w, h-1)],
                np.c_[np.zeros(h), np.arange(h)], np.c_[np.full(h, w-1), np.arange(h)]))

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
        x, y = original.T.copy()
        k1, k2, p1, p2, k3 = self._distortion
        for _ in range(20):
            r2 = x*x+y*y
            radial = 1+r2*(k1+r2*(k2+r2*k3))
            xq, yq = x*radial, y*radial
            x = (original[:, 0]-2*p1*xq*yq-p2*(r2+2*xq*xq))/radial
            y = (original[:, 1]-p1*(r2+2*yq*yq)-2*p2*xq*yq)/radial
        return np.column_stack((x, y))*np.diag(k)[:2]+k[:2, 2]

    def _distort(self, points):
        # Match librealsense rs2_project_point_to_pixel, including its Brown variants.
        x = (points[:, 0]-self._k[0, 2])/self._k[0, 0]
        y = (points[:, 1]-self._k[1, 2])/self._k[1, 1]
        r2 = x*x+y*y
        k1, k2, p1, p2, k3 = self._distortion
        radial = 1+r2*(k1+r2*(k2+r2*k3))
        tx, ty = (x, y) if self._lens_model == "brown_conrady" else (x*radial, y*radial)
        return np.column_stack(((x*radial+2*p1*tx*ty+p2*(r2+2*tx*tx))*self._k[0, 0]+self._k[0, 2],
                                (y*radial+p1*(r2+2*ty*ty)+2*p2*tx*ty)*self._k[1, 1]+self._k[1, 2]))

    def _distort_render(self, points):
        """Project render coordinates with float32 arithmetic.

        The exact float64 path above remains the source of truth for geometry
        checks and crop bounds. The render grid only needs pixel precision;
        keeping it in float32 also matches OpenCV's coordinate-map format.
        """
        points = np.asarray(points, dtype=np.float32)
        fx, fy = np.float32(self._k[0, 0]), np.float32(self._k[1, 1])
        cx, cy = np.float32(self._k[0, 2]), np.float32(self._k[1, 2])
        x = (points[:, 0]-cx)/fx
        y = (points[:, 1]-cy)/fy
        r2 = x*x+y*y
        k1, k2, p1, p2, k3 = np.asarray(self._distortion, dtype=np.float32)
        radial = 1+r2*(k1+r2*(k2+r2*k3))
        tx, ty = (x, y) if self._lens_model == "brown_conrady" else (x*radial, y*radial)
        return np.column_stack(((x*radial+2*p1*tx*ty+p2*(r2+2*tx*tx))*fx+cx,
                                (y*radial+p1*(r2+2*ty*ty)+2*p2*tx*ty)*fy+cy))

    def _render(self, color, matrix):
        self._map_cached = False
        if np.array_equal(matrix, np.eye(3)):
            self._render_path = "passthrough"
            return color
        h, w = color.shape[:2]
        crop = np.diag([self._zoom, self._zoom, 1.])
        crop[:2, 2] = (1-self._zoom)*self._center[:2]
        # Fixed-FOV rest frames need only the exact crop map: D(U(p)) == p.
        # Cache coordinates, never pixels/JPEG, so each new image is displayed.
        if np.array_equal(matrix, crop):
            self._render_path = "crop"
            self._map_cached = self._crop_map is not None
            if self._crop_map is None or self._crop_map[0] != self._zoom:
                y, x = np.indices((h, w), dtype=np.float32)
                source = np.stack((x, y), axis=-1)
                source = ((source-self._center[:2])/self._zoom
                          + self._center[:2]).astype(np.float32)
                self._crop_map = (self._zoom, source)
                self._map_cached = False
            return cv2.remap(color, self._crop_map[1], None, cv2.INTER_CUBIC)
        if self._distortion is None:
            self._render_path = "perspective"
            return cv2.warpPerspective(color, matrix, (w, h), flags=cv2.INTER_CUBIC)
        self._render_path = "lens_remap"
        key = (h, w, self._zoom, matrix.tobytes())
        if key == self._render_key:
            self._map_cached = True
            return cv2.remap(color, self._render_map, None, cv2.INTER_CUBIC)
        if self._lens_grid is None or self._lens_grid[0] != self._zoom:
            # Lens projection is smooth across this small, bounded warp. Compute
            # it on an 8px grid, then interpolate COORDINATES, not image pixels.
            # Padded half-pixel-aligned nodes make resize exactly reproduce
            # affine coordinate fields, including non-multiple image sizes.
            step = 8
            gh, gw = math.ceil(h/step)+2, math.ceil(w/step)+2
            y, x = np.meshgrid((np.arange(gh)+.5)*step-.5-step,
                               (np.arange(gw)+.5)*step-.5-step, indexing="ij")
            pixels = np.column_stack((x.ravel(), y.ravel()))
            pixels = self._center[:2]+(pixels-self._center[:2])/self._zoom
            self._lens_grid = (self._zoom, self._undistort(pixels).astype(np.float32), gh, gw)
        source = cv2.perspectiveTransform(
            self._lens_grid[1].reshape(-1, 1, 2), np.linalg.inv(matrix) @ crop).reshape(-1, 2)
        gh, gw = self._lens_grid[2:]
        source = self._distort_render(source).reshape(gh, gw, 2)
        source = cv2.resize(source, (gw*8, gh*8), interpolation=cv2.INTER_LINEAR)[8:8+h, 8:8+w].copy()
        # Exact float64 border checks already admitted this transform. Keep
        # interpolation roundoff inside the same cubic sampling support.
        np.clip(source[:, :, 0], 2., w-3., out=source[:, :, 0])
        np.clip(source[:, :, 1], 2., h-3., out=source[:, :, 1])
        self._render_key, self._render_map = key, source
        # Compose lens projection, crop and stabilization before sampling BGR.
        return cv2.remap(color, source, None, cv2.INTER_CUBIC)

    def _features(self):
        h, w = self._previous.shape
        mask = None
        if self._previous_depth is not None:
            valid = self._previous_depth > 0
            if valid.sum() > 0.2*valid.size:
                # Do not split one depth layer on tiny fluctuations, or expand
                # isolated missing samples into a full LK-window exclusion.
                # The relative tolerance is independent of the Z16 depth scale.
                threshold = 0.98*np.percentile(self._previous_depth[valid], 35)
                filtered = cv2.medianBlur(self._previous_depth, 3)
                mask = (filtered >= threshold).astype(np.uint8)*255
                # A background corner's LK window must not overlap a person edge.
                mask = cv2.erode(mask, np.ones((23, 23), np.uint8))
                # Filtering only classifies regions; never select a corner at
                # an originally invalid depth sample. Large holes stay excluded.
                mask[~valid] = 0
        self._background_mask = mask
        points = []
        for row, col in np.ndindex(3, 4):
            x, y = col*w//4, row*h//3
            ys, xs = slice(y, (row+1)*h//3), slice(x, (col+1)*w//4)
            found = cv2.goodFeaturesToTrack(
                self._previous[ys, xs], maxCorners=20, qualityLevel=0.01,
                minDistance=6, mask=None if mask is None else mask[ys, xs])
            if found is not None:
                points.append(found + np.float32([x, y]))
        # LK cost scales with track count. Only thin a fully populated grid,
        # keeping the strongest corners in each cell and full sparse support.
        if len(points) == 12 and min(map(len, points)) >= 12:
            points = [cell[:12] for cell in points]
        enough = sum(map(len, points)) >= 20
        self._depth_used = mask is not None and enough
        if mask is not None:
            return np.concatenate(points) if points else None
        return np.concatenate(points) if enough else cv2.goodFeaturesToTrack(
            self._previous, 150, 0.01, 8)

    @staticmethod
    def _supported(points, accepted, shape):
        return (bool(accepted.sum() >= max(10, 0.4*len(points)))
                and np.all(np.ptp(points[accepted], axis=0) >= np.array(shape[::-1])*0.35))

    def _motion(self, gray, ratio, capture_stamp=None):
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
        rotation = cv2.Rodrigues(np.array([0., 0., angle]))[0]
        if self._gyro_step is not None:
            predicted = self._project(self._tracking_k @ self._gyro_step @ self._tracking_ki, old)
            residual = new-predicted
            offset = np.median(residual[accepted], axis=0)
            supported = accepted & (np.linalg.norm(residual-offset, axis=1) < 1.5)
            visual_size = np.median(np.linalg.norm(new[accepted]-old[accepted], axis=1))
            gyro_size = np.median(np.linalg.norm(predicted[accepted]-old[accepted], axis=1))
            residual_size = np.median(np.linalg.norm(residual[accepted], axis=1))
            magnitude_agrees = (residual_size <= visual_size
                                and not (visual_size < 0.15 and gyro_size > 0.15))
            # Translation can cancel the mean angular flow, so absolute flow
            # magnitude alone is not a valid gyro test. Compare spatial shape
            # after independently removing each hypothesis's translation.
            flow = new-old
            inverse = self._project(
                self._tracking_k @ self._gyro_step.T @ self._tracking_ki, old)
            def centered_error(values):
                values = values[accepted]
                return np.median(np.linalg.norm(values-np.median(values, axis=0), axis=1))
            null_error = centered_error(flow)
            forward_error = centered_error(residual)
            inverse_error = centered_error(new-inverse)
            angular_shape = centered_error(predicted-old)
            observable = (angular_shape > 0.025
                          and forward_error < 0.8*min(null_error, inverse_error)
                          and min(null_error, inverse_error)-forward_error > 0.025)
            directional = (angular_shape > 0.08
                           and forward_error < 0.65*min(null_error, inverse_error)
                           and min(null_error, inverse_error)-forward_error > 0.05)
            agrees = magnitude_agrees and observable
            recent_support = 0 <= capture_stamp-self._last_gyro_support <= 0.15
            # Weak but non-contradictory visual shape may continue a recently
            # validated direction, without extending its blind-bridge deadline.
            continuation = (recent_support and magnitude_agrees
                            and forward_error <= null_error
                            and forward_error <= inverse_error)
            depth_fit = None
            if (not agrees and not directional and self._previous_depth is not None
                    and gyro_size > 0.15):
                xy = np.rint(depth_pixels).astype(int)
                inside = ((xy >= 0).all(axis=1)
                          & (xy < np.array(self._previous_depth.shape[::-1])).all(axis=1))
                depths = np.zeros(len(old))
                depths[inside] = self._previous_depth[xy[inside, 1], xy[inside, 0]]
                reference = np.linalg.norm(new-(old @ affine[:, :2].T+affine[:, 2]), axis=1)
                depth_fit = fit_depth_translation(
                    old, new, depths, self._tracking_k, self._gyro_step,
                    reference_errors=reference)
                if depth_fit is not None:
                    # Depth parallax must not itself grant gyro trust. The
                    # correct rotation must beat both zero and opposite gyro.
                    for alternative in (np.eye(3), self._gyro_step.T):
                        other = fit_depth_translation(
                            old, new, depths, self._tracking_k, alternative,
                            reference_errors=None)
                        if (other is not None and
                                (depth_fit["error_px"] >= 0.65*other["error_px"]
                                 or other["error_px"]-depth_fit["error_px"] <= 0.1)):
                            depth_fit = None
                            break
                if depth_fit is not None:
                    supported = depth_fit["inliers"]
            agrees = agrees or directional or depth_fit is not None or continuation
            if agrees and self._supported(old, supported, gray.shape):
                self._accepted_gyro = self._gyro_step
                # Zero-rate agreement cannot validate the direction of a later
                # blind rotation. Bridge only after observed, nontrivial gyro
                # motion actually improves the visual explanation.
                if gyro_size > 0.15 and (directional or depth_fit is not None):
                    self._last_gyro_support = capture_stamp
                self._depth_motion = depth_fit is not None
                return np.array([*np.median(residual[supported], axis=0)/ratio, 0.])
            # A subpixel turning point supplies no directional evidence; keep
            # prior support until its existing timeout, without refreshing it.
            # A measurable contradiction also forbids gyro-only bridging.
            contradiction = (forward_error > null_error+0.025
                             or forward_error > inverse_error+0.025)
            if contradiction:
                self._gyro_step = None
                self._last_gyro_support = -math.inf
        full_center = self._center[None, :2]
        residual = shift/ratio - (self._project(self._k @ rotation @ self._ki, full_center)[0]
                                   - full_center[0])
        return np.array([*residual, angle])

    def _translation(self, gray, ratio):
        # If depth says background is featureless, whole-image phase correlation
        # must not override that observation by tracking the moving foreground.
        # Its shift is also in distorted pixels, whereas the calibrated state is
        # in undistorted pixels. Use LK or release compensation for a lens dropout.
        if self._background_mask is not None or self._distortion is not None:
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
        return np.array([shift[0]/ratio, shift[1]/ratio, 0.]) if supported >= 3 else None

    def _matrix(self, rotation, shift):
        matrix = self._k @ rotation @ self._ki
        matrix[:2] += shift[:, None]*matrix[2]
        return matrix

    def _bounded_transform(self, rotation, shift, dt=1/30):
        angles = cv2.Rodrigues(rotation)[0].ravel()
        requested = self._matrix(rotation, shift)
        displacement = self._project(requested, self._corners[:, :2])-self._corners[:, :2]
        if self._zoom == 1 and np.max(np.abs(displacement)) <= 0.25:
            identity = np.eye(3)
            self._crop_limited = False
            return identity, identity, identity
        self._zoom = self._ZOOM
        crop = np.diag([self._zoom, self._zoom, 1.])
        crop[:2, 2] = (1-self._zoom)*self._center[:2]
        def fits(inverse, translation, zoom):
            if self._distortion is not None:
                if zoom not in self._lens_edges:
                    pixels = self._center[:2]+(self._border-self._center[:2])/zoom
                    self._lens_edges[zoom] = self._undistort(pixels)
                rays = np.c_[self._lens_edges[zoom]-translation,
                             np.ones(len(self._border))] @ inverse.T
                if not np.all(rays[:, 2] > 1e-7):
                    return False
                source = rays[:, :2]/rays[:, 2:]
                source = self._distort(source)
                return (np.isfinite(source).all() and np.all(source >= 2)
                        and np.all(source <= [self._shape[1]-3, self._shape[0]-3]))
            corners = self._center + self._corner_offsets/zoom
            rays = (corners[:, :2]-translation) @ inverse[:, :2].T + inverse[:, 2]
            return np.all(rays @ self._planes.T >= 1e-7)

        full_inverse = self._k @ rotation.T @ self._ki
        requested_center = self._project(requested, self._center[None, :2])[0]

        def bounded(zoom, prefer_rotation=False):
            if prefer_rotation and fits(full_inverse, np.zeros(2), zoom):
                # A clipped vertical footfall must not modulate a roll that
                # already fits. Only display allocation changes; remembered
                # trajectory keeps its independent, wider saturation budget.
                reduced_rotation, translation = rotation, np.zeros(2)
            else:
                low, high = 0., 1.
                for _ in range(12):
                    middle = (low+high)/2
                    inverse = self._k @ cv2.Rodrigues(-angles*middle)[0] @ self._ki
                    if fits(inverse, shift*middle, zoom):
                        low = middle
                    else:
                        high = middle
                reduced_rotation = cv2.Rodrigues(angles*low)[0]
                translation = shift*low
            inverse = self._k @ reduced_rotation.T @ self._ki
            target = requested_center-self._project(
                self._k @ reduced_rotation @ self._ki, self._center[None, :2])[0]
            # Restore each axis of the requested center displacement within
            # the border constraints. Include displacement from limited yaw or
            # pitch, so a clipped footfall cannot release sideways correction.
            for axis in range(2):
                candidate = translation.copy()
                candidate[axis] = target[axis]
                if fits(inverse, candidate, zoom):
                    translation = candidate
                    continue
                start, end = translation[axis], target[axis]
                low_axis, high_axis = 0., 1.
                for _ in range(12):
                    middle = (low_axis+high_axis)/2
                    candidate[axis] = start+(end-start)*middle
                    if fits(inverse, candidate, zoom):
                        low_axis = middle
                    else:
                        high_axis = middle
                translation[axis] = start+(end-start)*low_axis
            return self._matrix(reduced_rotation, translation), reduced_rotation

        self._crop_limited = not fits(full_inverse, shift, self._zoom)
        display = requested
        if self._crop_limited:
            display, _ = bounded(self._zoom, prefer_rotation=True)
        # Display clipping must not itself move the virtual trajectory on each
        # footfall. Bound the remembered state separately during sustained pans.
        correction, state_rotation = requested, rotation
        if not fits(full_inverse, shift, self._STATE_ZOOM):
            correction, state_rotation = bounded(self._STATE_ZOOM)
        return crop @ display, correction, state_rotation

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
        # Include only the fraction of the oldest interval inside the window.
        # Even after a skipped preview frame the estimate uses capture time.
        if duration > window:
            interval, first = self._pan_history[0]
            excess = first*(duration-window)/interval
            net -= excess
            travel -= abs(excess)
        # Alternating steps, a stop or a reversal must not pull the view
        # along the old pan. The trend can only release existing correction.
        if net*dx < 0 and net*correction >= 0:
            # The new direction has already taken up the old compensation.
            self._pan_history.clear()
        if (duration < .125 or abs(net) < .55*travel or abs(dx) < .15
                or net*correction >= 0 or net*dx <= 0):
            return 0.
        # Ignore sway that can reverse within the crop. Ramp up over the
        # next 30% of a margin, retaining half a margin for smoothing.
        margin = self._center[0]*(1-1/self._ZOOM)-2
        if margin <= 0 or abs(net) <= 1.1*margin:
            return 0.
        gain = min(1., (abs(net)-1.1*margin)/(.3*margin))
        # Limit the influence of short bursts and stale estimates on slowdown.
        speed = abs(net)/max(.25, min(duration, window))
        deadband = margin/(2*self._SMOOTHING_S)
        release = min(2*abs(dx), gain*max(0., speed-deadband)*dt)
        return min(1., release/abs(correction))

    def _filter(self, motion, dt, *, tracked=True):
        step_rotation = (self._accepted_gyro if self._accepted_gyro is not None
                         else cv2.Rodrigues(np.array([0., 0., motion[2]]))[0])
        step = self._matrix(step_rotation, motion[:2])
        prior = self._correction @ np.linalg.inv(step)
        rotation = self._rotation @ step_rotation.T
        center = self._center[None, :2]
        target = self._project(prior, center)[0]
        shift = target-self._project(self._k @ rotation @ self._ki, center)[0]
        keep, vertical = math.exp(-dt/self._SMOOTHING_S), math.exp(-dt/self._VERTICAL_SMOOTHING_S)
        angles = cv2.Rodrigues(rotation)[0].ravel()*[vertical, keep, keep]
        release = 0.
        if tracked:
            dx = self._project(step, center)[0, 0]-center[0, 0]
            release = self._pan_release(dx, target[0]-center[0, 0], dt)
        else:
            self._pan_history.clear()
        self._pan_follow = release > 0.
        angles[1] *= 1-release
        shift[0] *= 1-release
        return self._bounded_transform(cv2.Rodrigues(angles)[0], shift*[keep, vertical], dt)

    def _rest_matrix(self, matrix):
        """Snap only negligible display corrections, keeping trajectory/FOV.

        A valid stationary window is required; a tracking dropout is not rest.
        Check source-pixel displacement on every distorted edge and an interior
        grid with a conservative 0.05px threshold before using the crop cache.
        """
        if self._quiet_s < 0.25 or self._zoom == 1.:
            return matrix
        if self._rest_grid is None or self._rest_grid[0] != self._zoom:
            h, w = self._shape
            y, x = np.meshgrid(np.linspace(0, h-1, 7), np.linspace(0, w-1, 9))
            pixels = np.column_stack((x.ravel(), y.ravel()))
            if self._distortion is not None:
                pixels = np.concatenate((pixels, self._border))
            crop_pixels = self._center[:2]+(pixels-self._center[:2])/self._zoom
            rays = self._undistort(crop_pixels) if self._distortion is not None else pixels
            self._rest_grid = (self._zoom, crop_pixels, rays)
        _, crop_pixels, rays = self._rest_grid
        crop = np.diag([self._zoom, self._zoom, 1.])
        crop[:2, 2] = (1-self._zoom)*self._center[:2]
        if self._distortion is None:
            source = self._project(np.linalg.inv(matrix), rays)
        else:
            source = self._distort(self._project(np.linalg.inv(matrix) @ crop, rays))
        if np.max(np.linalg.norm(source-crop_pixels, axis=1)) < 0.05:
            return crop
        return matrix

    def process(self, color, depth, stamp, *, capture_stamp=None, imu_stamp=None):
        """Return same-sized BGR preview, leaving input RGB-D untouched."""
        h, w = color.shape[:2]
        ratio = self._tracking_scale(w)
        gray = cv2.resize(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY),
                          (round(w*ratio), round(h*ratio)), interpolation=cv2.INTER_AREA)
        gray = self._clahe.apply(gray)
        capture_stamp = stamp if capture_stamp is None else capture_stamp
        # Visual continuity uses the RGB SDK clock. Exposure-midpoint metadata
        # affects gyro integration only; losing it must not restart the crop.
        imu_stamp = capture_stamp if imu_stamp is None else imu_stamp
        dt = stamp-self._stamp if self._stamp is not None else 0
        capture_dt = capture_stamp-self._capture_stamp if self._capture_stamp is not None else 0
        continuous = (self._previous is not None and self._shape == (h, w)
                      and 0 < dt <= 0.5 and 0 < capture_dt <= 0.5)
        if self._capture_stamp is not None and not capture_dt > 0:
            self.reset_imu()
        if self._imu_stamp is not None and not 0 < imu_stamp-self._imu_stamp <= 0.5:
            self.reset_imu()
        self._accepted_gyro = self._gyro_step = None
        self._depth_used = self._depth_motion = False
        observed_gyro = None
        motion, imu_frame, model = None, "uncalibrated", "none"
        if not continuous:
            self._shape = (h, w)
            self._prepare_camera(self._shape)
            self._reset()
        else:
            if self.imu_calibrated and self._calibrated_k:
                if self._imu_stamp is not None:
                    self._gyro_step = self.gyro.rotation(self._imu_stamp, imu_stamp)
                    imu_frame = self.gyro.rotation_status
                else:
                    imu_frame = "no_history"
            elif self.imu_calibrated:
                imu_frame = "no_intrinsics"
            observed_gyro = self._gyro_step
            try:
                motion = self._motion(gray, ratio, capture_stamp)
                if motion is not None:
                    model = "depth_gyro_flow" if self._depth_motion else "background_flow"
                elif (self._gyro_step is not None
                      and 0 <= capture_stamp-self._last_gyro_support <= 0.15):
                    self._accepted_gyro = self._gyro_step
                    motion = np.zeros(3)
                    model = "gyro_bridge"
                else:
                    motion = self._translation(gray, ratio)
                    if motion is not None:
                        model = "phase_correlation"
            except cv2.error:
                motion = None
                self._accepted_gyro = None
            if self._accepted_gyro is not None:
                imu_frame = "used"
            elif imu_frame == "available":
                imu_frame = "visual_rejected"
            self._imu_recent.append(imu_frame == "used")
        quiet = False
        tracked = model in ("background_flow", "depth_gyro_flow")
        if tracked:
            step_rotation = (self._accepted_gyro if self._accepted_gyro is not None
                             else cv2.Rodrigues(np.array([0., 0., motion[2]]))[0])
            step = self._matrix(step_rotation, motion[:2])
            quiet = np.max(np.linalg.norm(
                self._project(step, self._corners[:, :2])-self._corners[:, :2], axis=1)) < 0.15
            if observed_gyro is not None:
                angular_flow = self._project(
                    self._k @ observed_gyro @ self._ki, self._corners[:, :2])-self._corners[:, :2]
                quiet = quiet and np.max(np.linalg.norm(angular_flow, axis=1)) < 0.15
        self._quiet_s = self._quiet_s+capture_dt if quiet and continuous else 0.
        if motion is None:
            motion = np.zeros(3)  # Ease out compensation during a short dropout.
        matrix, self._correction, self._rotation = self._filter(
            motion, capture_dt if continuous else 1/30, tracked=tracked)
        matrix = self._rest_matrix(matrix)
        output = self._render(color, matrix)
        self._previous, self._stamp, self._capture_stamp = gray, stamp, capture_stamp
        self._imu_stamp = imu_stamp
        self._previous_depth = (cv2.resize(depth, gray.shape[::-1], interpolation=cv2.INTER_NEAREST)
                                if depth is not None and depth.shape == (h, w) else None)
        mode = ("rgbd" if self._depth_used else "rgb") + ("_imu" if self._accepted_gyro is not None else "")
        self.status = {"mode": mode, "imu_calibrated": self.imu_calibrated,
                       "imu_source": self._imu_source if self.imu_calibrated else "none",
                       "imu_sync": ("sensor_clock" if self._imu_source == "d435i" else "manual")
                                   if self.imu_calibrated else "disabled",
                       "imu_offset_ms": round(1000*self.gyro.offset, 1), "imu_frame": imu_frame,
                       "imu_used_pct": round(100*sum(self._imu_recent)/max(1, len(self._imu_recent))),
                       "zoom": round(self._zoom, 3), "crop_limited": self._crop_limited,
                       "pan_follow": self._pan_follow,
                       "motion_model": model, "gyro_geometry": self._calibrated_k,
                       "lens_model": self._lens_model, "depth_motion": self._depth_motion,
                       "render_path": self._render_path, "render_map_cached": self._map_cached}
        return output

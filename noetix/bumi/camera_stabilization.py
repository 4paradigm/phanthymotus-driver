"""RGB preview stabilization assisted by depth/gyro, no future-frame queue.

Independent implementation of the inertial virtual-camera approach described by
Yoshiaki Sato's virtualgimbal_ros (BSD-3-Clause):
https://github.com/yossato/virtualgimbal_ros
The ROS1/OpenCL implementation is not bundled or required.
Crop size follows the required field of view, inspired by Gyroflow's adaptive zoom.
"""
from __future__ import annotations

import math
from collections import deque

import cv2
import numpy as np

try:
    from .visual_odometry_contract import finite, quat_matrix
except ImportError:  # Flat /work modules in the Bumi image.
    from visual_odometry_contract import finite, quat_matrix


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
        self._camera_to_body = np.array(quat_matrix([v/norm for v in q]))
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
                or not math.isfinite(stamp) or np.linalg.norm(values) > 30):
            return False
        if self.samples and stamp <= self.samples[-1][0]:
            return False
        self.samples.append((stamp, self._camera_to_body.T @ values))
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
        samples = list(self.samples)
        times = np.fromiter((stamp for stamp, _ in samples), dtype=float)
        first = max(0, np.searchsorted(times, begin, side="right")-1)
        last = np.searchsorted(times, end, side="left")+1
        times = times[first:last]
        if len(times) > 1 and np.diff(times).max() > 0.1:
            self.rotation_status = "sample_gap"
            return None
        rates = np.array([rate for _, rate in samples[first:last]])
        knots = np.r_[begin, times[(times > begin) & (times < end)], end]
        omega = np.column_stack([np.interp(knots, times, rates[:, axis]) for axis in range(3)])
        rotation = np.eye(3)
        for index, dt in enumerate(np.diff(knots)):
            # Gyro is camera motion; image rays rotate in the opposite direction.
            delta = -0.5*(omega[index]+omega[index+1])*dt
            rotation = cv2.Rodrigues(delta)[0] @ rotation
        self.rotation_status = "available"
        return rotation


def _estimate_imu_offset(observations, samples, initial_offset):
    """Match visual and inertial rotation increments in the optical axes."""
    if len(samples) < 2:
        return None
    times = np.array([stamp for stamp, _ in samples])
    rates = -np.array([rate for _, rate in samples])  # Scene rotation.
    offsets = initial_offset + np.linspace(-0.12, 0.12, 25)
    offsets = offsets[np.abs(offsets) <= 1.0]
    history = np.asarray(observations)
    begin, end = history[:, :2].T
    visual = history[:, 2:]
    first = np.searchsorted(times, begin-offsets[-1], side="right")-1
    last = np.searchsorted(times, end-offsets[0], side="left")
    # Every candidate must use the same observations, with no gyro extrapolation.
    gap_count = np.r_[0, np.cumsum(np.diff(times) > 0.1)]
    covered = ((first >= 0) & (last < len(times))
               & (gap_count[np.minimum(last, len(times)-1)] == gap_count[np.maximum(first, 0)]))
    if covered.sum() < 24:
        return None
    begin, end, visual = begin[covered], end[covered], visual[covered]
    if end[-1]-begin[0] < 1.0:
        return None

    # Integral of the linearly interpolated gyro, evaluated at all candidate times.
    intervals = np.diff(times)
    integral = np.vstack((np.zeros(3), np.cumsum(
        0.5*(rates[:-1]+rates[1:])*intervals[:, None], axis=0)))

    def angle_at(query):
        index = np.clip(np.searchsorted(times, query, side="right")-1, 0, len(times)-2)
        dt = (query-times[index])[..., None]
        slope = (rates[index+1]-rates[index])/intervals[index, None]
        return integral[index] + dt*(rates[index]+0.5*dt*slope)

    predicted = angle_at(end[:, None]-offsets) - angle_at(begin[:, None]-offsets)

    def score(measured, expected):
        # A constant bias or rate does not establish temporal alignment.
        error = measured[:, None]-expected
        error -= np.median(error, axis=0)
        signal = np.median(np.abs(measured-np.median(measured)))
        return np.minimum(np.abs(error), 3*signal).mean(axis=0), signal

    candidates = []
    for axis in range(3):
        measured, expected = visual[:, axis], predicted[:, :, axis]
        errors, signal = score(measured, expected)
        best = int(np.argmin(errors))
        if signal < 0.0015 or best in (0, len(offsets)-1) or errors[best] > 0.45*signal:
            continue
        distant = np.abs(offsets-offsets[best]) >= 0.029
        if np.min(errors[distant]) - errors[best] < 0.06*signal:
            continue
        halves = (slice(None, len(visual)//2), slice(len(visual)//2, None))
        checks = [score(measured[half], expected[half]) for half in halves]
        if all(s >= 0.001 and abs(offsets[np.argmin(e)]-offsets[best]) <= 0.031 for e, s in checks):
            candidates.append(offsets[best])
    if candidates and max(candidates)-min(candidates) <= 0.031:
        return float(np.median(candidates))
    return None


class CameraStabilizer:
    """Gyro-assisted SO(3) smoothing plus depth-selected visual XY residuals."""

    _ZOOM = 1.0 / 0.82
    _ZOOM_IN_PER_S = 1.7
    _ZOOM_OUT_PER_S = 0.12
    _ZOOM_HOLD_S = 0.45
    _SMOOTHING_S = 0.35

    def __init__(self, intrinsics=None, *, camera_to_body=None,
                 imu_time_offset_s=0.0, imu_calibrated=False, imu_auto_sync=True):
        self.gyro = GyroBuffer(camera_to_body, imu_time_offset_s)
        self.imu_calibrated = imu_calibrated is True
        self._initial_offset = self.gyro.offset
        self._auto_sync = imu_auto_sync is True and not self.imu_calibrated
        self._sync_locked = False
        self._sync_frames = deque(maxlen=75)
        self._imu_recent = deque(maxlen=60)
        self._sync_check = -math.inf
        self._intrinsics = intrinsics or {}
        self._calibrated_k = False
        self._previous = self._previous_depth = None
        self._stamp = self._capture_stamp = None
        self._shape = None
        self._window = None
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self._gyro_step = self._accepted_gyro = None
        self._last_gyro_support = -math.inf
        self._depth_used = False
        self.status = {"mode": "rgb", "imu_calibrated": self.imu_calibrated}
        self._reset()

    def _reset(self):
        self._correction = np.eye(3)  # Current -> virtual pixels, before crop.
        self._rotation = np.eye(3)    # Physical rotation of that homography.
        self._zoom, self._zoom_hold = 1., 0.

    def add_imu(self, data):
        try:
            stamp = data["stamp_ns"]
            if type(stamp) is not int or stamp <= 0:
                return False
            return self.gyro.add(stamp / 1e9, data["angular_vel"])
        except (KeyError, TypeError, ValueError):
            return False

    def needs_preview_imu(self, capture_stamp):
        """Wait for a newer gyro sample only after the time offset is known."""
        if (not self._calibrated_k or not self.gyro.samples
                or (self._auto_sync and not self._sync_locked)):
            return False
        lag = capture_stamp-self.gyro.offset-self.gyro.samples[-1][0]
        return 0 < lag <= 0.12

    def _prepare_camera(self, shape):
        h, w = shape
        intr = self._intrinsics
        fields = [intr.get(key) for key in ("fx", "fy", "ppx", "ppy")]
        self._calibrated_k = (
            all(isinstance(v, (float, int)) and not isinstance(v, bool)
                and math.isfinite(v) for v in fields)
            and fields[0] > 0 and fields[1] > 0
            and intr.get("width") == w and intr.get("height") == h
            and not any(abs(v) > 1e-9 for v in intr.get("coeffs", [])))
        if self._calibrated_k:
            fx, fy, cx, cy = fields
        else:
            # Image-plane algebra only: never use this K for gyro pitch/yaw,
            # physical ranges or the camera_info declaration.
            fx, fy, cx, cy = 1.0, 1.0, (w-1)/2, (h-1)/2
        self._k = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]])
        self._ki = np.linalg.inv(self._k)
        self._center = np.array([(w-1)/2, (h-1)/2, 1.])
        self._corner_offsets = (
            np.array([[0, 0, 1], [w-1, 0, 1], [0, h-1, 1], [w-1, h-1, 1.]])
            - self._center)
        self._min_zoom = max((w-1)/(w-5-2e-6), (h-1)/(h-5-2e-6))
        # Source-image half planes; two pixels of support for cubic sampling.
        self._planes = np.array([[1, 0, -2], [-1, 0, w-3], [0, 1, -2],
                                 [0, -1, h-3], [0, 0, 1.]])

    @staticmethod
    def _project(matrix, points):
        projected = np.c_[points, np.ones(len(points))] @ matrix.T
        return projected[:, :2] / projected[:, 2:]

    def _features(self):
        h, w = self._previous.shape
        mask = None
        if self._previous_depth is not None:
            depth = self._previous_depth
            valid = depth[depth > 0]
            if len(valid) > 0.2*depth.size:
                # Prefer farther background over nearby people/objects.
                mask = ((depth > 0) & (depth >= np.percentile(valid, 35))).astype(np.uint8)*255
        points = []
        for row in range(3):
            for col in range(4):
                x, y = col*w//4, row*h//3
                ys, xs = slice(y, (row+1)*h//3), slice(x, (col+1)*w//4)
                found = cv2.goodFeaturesToTrack(
                    self._previous[ys, xs], maxCorners=20, qualityLevel=0.01,
                    minDistance=6, mask=None if mask is None else mask[ys, xs])
                if found is not None:
                    points.append(found + np.float32([x, y]))
        points = np.concatenate(points) if points else None
        self._depth_used = mask is not None and points is not None and len(points) >= 20
        if points is None or len(points) < 20:
            points = cv2.goodFeaturesToTrack(self._previous, 150, 0.01, 8)
        return points

    @staticmethod
    def _supported(points, accepted, shape):
        if accepted.sum() < max(10, 0.4*len(points)):
            return False
        h, w = shape
        return np.all(np.ptp(points[accepted], axis=0) >= np.array([w, h])*0.35)

    def _observe_rotation(self, capture_stamp, old, new, ratio):
        # Fit small-angle rotational flow in normalized optical coordinates.
        # Fit rotation independently of the common XY shift between images.
        focal = self._k.diagonal()[:2]*ratio
        x, y = ((old-self._k[:2, 2]*ratio)/focal).T
        horizontal = np.column_stack((-x*y, x*x, -y))
        vertical = np.column_stack((-y*y, x*y, x))
        flow = (new-old)/focal
        flow -= flow.mean(axis=0)
        design = np.vstack((horizontal-horizontal.mean(axis=0), vertical-vertical.mean(axis=0)))
        angles, _, rank, singular = np.linalg.lstsq(design, flow.T.ravel(), rcond=None)
        if rank < 3 or singular[-1] < 0.03*singular[0]:
            return
        self._sync_frames.append((self._capture_stamp, capture_stamp, *angles))
        if len(self._sync_frames) < 25 or capture_stamp-self._sync_check < 0.5:
            return
        self._sync_check = capture_stamp
        offset = _estimate_imu_offset(self._sync_frames, self.gyro.samples, self._initial_offset)
        if offset is not None:
            self.gyro.offset = offset
            self._sync_locked = True
            self._last_gyro_support = -math.inf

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
        motion = None
        if self._gyro_step is not None:
            small_k = np.diag([ratio, ratio, 1.]) @ self._k
            predicted = self._project(small_k @ self._gyro_step @ np.linalg.inv(small_k), old)
            residual = new-predicted
            shift = np.median(residual, axis=0)
            accepted = np.linalg.norm(residual-shift, axis=1) < 1.5
            # Nominal mount/offset are not measured calibration. Verify the gyro
            # projection against distributed visual observations before using it.
            agrees = (np.median(np.linalg.norm(residual, axis=1))
                      <= np.median(np.linalg.norm(new-old, axis=1))+0.75)
            if agrees and self._supported(old, accepted, gray.shape):
                self._accepted_gyro = self._gyro_step
                motion = np.array([*np.median(residual[accepted], axis=0)/ratio, 0.])
            else:
                # Contradictory observations also invalidate gyro-only bridging.
                self._gyro_step = None
                self._last_gyro_support = -math.inf
        syncing = (self._auto_sync and not self._sync_locked and self._calibrated_k
                   and bool(self.gyro.samples) and capture_stamp is not None)
        if motion is not None and not syncing:
            return motion
        affine, inliers = cv2.estimateAffinePartial2D(
            old, new, method=cv2.RANSAC, ransacReprojThreshold=1.5)
        if affine is None or inliers is None or not np.isfinite(affine).all():
            return motion
        background = inliers.ravel() != 0
        if not self._supported(old, background, gray.shape):
            return motion
        angle = math.atan2(affine[1, 0], affine[0, 0])
        center = (np.array(gray.shape[::-1])-1)/2
        shift = affine[:, :2] @ center + affine[:, 2]-center
        if (not 0.95 <= math.hypot(affine[0, 0], affine[1, 0]) <= 1.05
                or abs(angle) > math.radians(10) or np.linalg.norm(shift) > min(gray.shape)*0.2):
            return motion
        if syncing:
            self._observe_rotation(capture_stamp, old[background], new[background], ratio)
        if motion is not None:
            return motion
        rotation = cv2.Rodrigues(np.array([0., 0., angle]))[0]
        full_center = center[None, :]/ratio
        residual = (shift/ratio - (self._project(self._k @ rotation @ self._ki, full_center)[0]
                                  - full_center[0]))
        return np.array([*residual, angle])

    def _translation(self, gray, ratio):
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

    def _bounded_transform(self, rotation, shift, dt=1/30):
        """Crop to fit the correction, limiting motion at the crop boundary."""
        vector = cv2.Rodrigues(rotation)[0]
        rotation = cv2.Rodrigues(vector)[0]
        inverse = self._k @ rotation.T @ self._ki
        center_ray = inverse @ self._center - inverse[:, :2] @ shift
        corner_rays = self._corner_offsets @ inverse.T
        source = center_ray + corner_rays
        stationary = (np.all(source[:, 2] > 0) and
                      np.max(np.abs(source[:, :2]/source[:, 2:] -
                                    (self._center+self._corner_offsets)[:, :2])) <= 0.25)
        desired = 1.
        if not stationary:
            margins = center_ray @ self._planes.T - 1e-6
            # Each corner's ray moves toward the center in proportion to 1/zoom.
            offsets = corner_rays @ self._planes.T
            desired = (self._ZOOM if np.any(margins <= 0) else
                       float(np.clip(np.max(-offsets/margins), self._min_zoom, self._ZOOM)))

        if desired > self._zoom:
            # A motion spike must not zoom the whole image in one frame.
            self._zoom = min(desired, self._zoom + self._ZOOM_IN_PER_S*min(dt, 1/15))
            self._zoom_hold = self._ZOOM_HOLD_S
        else:
            remaining_hold = self._zoom_hold
            self._zoom_hold = max(0., remaining_hold-dt)
            self._zoom = max(desired, self._zoom - self._ZOOM_OUT_PER_S*max(0., dt-remaining_hold))
        if stationary and self._zoom <= self._min_zoom:
            self._zoom, self._zoom_hold = 1., 0.
            identity = np.eye(3)
            return identity, identity, identity

        zoom = self._zoom = max(self._zoom, self._min_zoom)
        crop = np.diag([zoom, zoom, 1.])
        crop[:2, 2] = (1-zoom)*self._center[:2]
        corners = self._center + self._corner_offsets/zoom

        if np.any((center_ray + corner_rays/zoom) @ self._planes.T < 1e-7):
            # Keep rotation and translation together as the available crop
            # grows. Clipping each separately can undo their mutual cancellation.
            low, high = 0., 1.
            for _ in range(10):
                middle = (low+high)/2
                inverse = self._k @ cv2.Rodrigues(-vector*middle)[0] @ self._ki
                rays = (corners[:, :2] - shift*middle) @ inverse[:, :2].T + inverse[:, 2]
                if np.all(rays @ self._planes.T >= 1e-7):
                    low = middle
                else:
                    high = middle
            rotation = cv2.Rodrigues(vector*low)[0]
            shift = shift*low
        correction = self._k @ rotation @ self._ki
        correction[:2] += shift[:, None]*correction[2]
        return crop @ correction, correction, rotation

    def _filter(self, motion, dt):
        step_rotation = (self._accepted_gyro if self._accepted_gyro is not None
                         else cv2.Rodrigues(np.array([0., 0., motion[2]]))[0])
        step = self._k @ step_rotation @ self._ki
        translation = np.eye(3)
        translation[:2, 2] = motion[:2]
        prior = self._correction @ np.linalg.inv(translation @ step)
        rotation = self._rotation @ step_rotation.T
        rotational_prior = self._k @ rotation @ self._ki
        center = self._center[None, :2]
        shift = self._project(prior, center)[0]-self._project(rotational_prior, center)[0]
        # Geodesic causal low-pass on SO(3). No velocity prediction which could
        # lead and amplify slow sway like the old constant-velocity filter.
        keep = math.exp(-dt/self._SMOOTHING_S)
        rotation = cv2.Rodrigues(cv2.Rodrigues(rotation)[0]*keep)[0]
        return self._bounded_transform(rotation, shift*keep, dt)

    def process(self, color, depth, stamp, *, capture_stamp=None):
        """Return a display-only RGB frame; depth only selects background features."""
        h, w = color.shape[:2]
        ratio = min(1., 320./w)
        gray = cv2.resize(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY),
                          (round(w*ratio), round(h*ratio)), interpolation=cv2.INTER_AREA)
        gray = self._clahe.apply(gray)
        capture_stamp = stamp if capture_stamp is None else capture_stamp
        dt = stamp-self._stamp if self._stamp is not None else 0
        capture_dt = (capture_stamp-self._capture_stamp
                      if self._capture_stamp is not None else 0)
        continuous = (self._previous is not None and self._shape == (h, w)
                      and 0 < dt <= 0.5 and 0 < capture_dt <= 0.5)
        if self._capture_stamp is not None and capture_dt <= 0:
            self.gyro.samples.clear()
            self.gyro.offset = self._initial_offset
            self._sync_locked = False
        self._accepted_gyro = self._gyro_step = None
        self._depth_used = False
        imu_frame = "waiting"
        if not continuous:
            self._shape = (h, w)
            self._prepare_camera(self._shape)
            self._reset()
            self._last_gyro_support = -math.inf
            self._sync_frames.clear()
            self._imu_recent.clear()
            self._sync_check = -math.inf
            motion = np.zeros(3)
        else:
            imu_frame = "no_intrinsics"
            if self._calibrated_k and self._capture_stamp is not None:
                self._gyro_step = self.gyro.rotation(self._capture_stamp, capture_stamp)
                imu_frame = self.gyro.rotation_status
            try:
                previous_offset = self.gyro.offset
                motion = self._motion(gray, ratio, capture_stamp)
                if self._accepted_gyro is not None and self.gyro.offset == previous_offset:
                    self._last_gyro_support = capture_stamp
                if motion is None and self._gyro_step is not None and (
                        self.imu_calibrated or 0 <= capture_stamp-self._last_gyro_support <= 0.3):
                    self._accepted_gyro = self._gyro_step
                    motion = np.zeros(3)
                if motion is None:
                    motion = self._translation(gray, ratio)
            except cv2.error:
                motion = None
            if motion is None:
                motion = np.zeros(3)  # Release old compensation without a snap.
            if self._accepted_gyro is not None:
                imu_frame = "used"
            elif imu_frame == "available":
                imu_frame = "unconfirmed" if self._gyro_step is not None else "visual_rejected"
            self._imu_recent.append(imu_frame == "used")
        matrix, self._correction, self._rotation = self._filter(motion, capture_dt if continuous else 1/30)
        # The same homography combines crop, XY and rotation in one RGB sample.
        output = (color if np.array_equal(matrix, np.eye(3)) else
                  cv2.warpPerspective(color, matrix, (w, h), flags=cv2.INTER_CUBIC))
        self._previous, self._stamp, self._capture_stamp = gray, stamp, capture_stamp
        self._previous_depth = (cv2.resize(depth, gray.shape[::-1], interpolation=cv2.INTER_NEAREST)
                                if depth is not None else None)
        mode = ("rgbd" if self._depth_used else "rgb") + ("_imu" if self._accepted_gyro is not None else "")
        sync = ("unavailable" if not self._calibrated_k else "manual" if not self._auto_sync
                else "locked" if self._sync_locked else "searching")
        self.status = {"mode": mode, "imu_calibrated": self.imu_calibrated,
                       "imu_sync": sync, "imu_offset_ms": round(1000*self.gyro.offset, 1),
                       "imu_frame": imu_frame,
                       "imu_used_pct": round(100*sum(self._imu_recent)/max(1, len(self._imu_recent))),
                       "zoom": round(self._zoom, 3)}
        return output

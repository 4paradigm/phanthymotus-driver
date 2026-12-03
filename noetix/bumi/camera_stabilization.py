"""RGB-D/gyro virtual camera, one resampling pass, no future-frame queue.

Independent implementation of the inertial virtual-camera approach described by
Yoshiaki Sato's virtualgimbal_ros (BSD-3-Clause):
https://github.com/yossato/virtualgimbal_ros
The ROS1/OpenCL implementation is not bundled or required.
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
        if (not self.samples or not 0 < end-begin <= 0.5
                or begin < self.samples[0][0] or end > self.samples[-1][0]+0.05):
            return None
        # Retain the bracketing sample, not seconds of already-used history.
        while len(self.samples) > 2 and self.samples[1][0] <= begin:
            self.samples.popleft()
        samples = list(self.samples)
        times = np.array([item[0] for item in samples])
        rates = np.array([item[1] for item in samples])
        knots = np.r_[begin, times[(times > begin) & (times < end)], end]
        first = max(0, np.searchsorted(times, begin, side="right")-1)
        last = np.searchsorted(times, end, side="left")+1
        relevant = times[first:last]
        if len(relevant) > 1 and np.diff(relevant).max() > 0.1:
            return None
        omega = np.column_stack([np.interp(knots, times, rates[:, axis]) for axis in range(3)])
        rotation = np.eye(3)
        for index, dt in enumerate(np.diff(knots)):
            # Gyro is camera motion; image rays rotate in the opposite direction.
            delta = -0.5*(omega[index]+omega[index+1])*dt
            rotation = cv2.Rodrigues(delta)[0] @ rotation
        return rotation


class CameraStabilizer:
    """Gyro-assisted SO(3) smoothing plus depth-selected visual XY residuals."""

    _ZOOM = 1.0 / 0.82
    _SMOOTHING_S = 0.35

    def __init__(self, intrinsics=None, *, camera_to_body=None,
                 imu_time_offset_s=0.0, imu_calibrated=False):
        self.gyro = GyroBuffer(camera_to_body, imu_time_offset_s)
        self.imu_calibrated = imu_calibrated is True
        self._intrinsics = intrinsics or {}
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

    def add_imu(self, data):
        try:
            stamp = data["stamp_ns"]
            if type(stamp) is not int or stamp <= 0:
                return False
            return self.gyro.add(stamp / 1e9, data["angular_vel"])
        except (KeyError, TypeError, ValueError):
            return False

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
        self._crop = np.array([
            [self._ZOOM, 0, (1-self._ZOOM)*self._center[0]],
            [0, self._ZOOM, (1-self._ZOOM)*self._center[1]], [0, 0, 1.]])
        self._corners = np.array([[0, 0, 1], [w-1, 0, 1], [0, h-1, 1], [w-1, h-1, 1.]])
        self._corners = self._corners @ np.linalg.inv(self._crop).T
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

    def _motion(self, gray, ratio):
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
                return np.array([*np.median(residual[accepted], axis=0)/ratio, 0.])
            # Contradictory observations also invalidate gyro-only bridging.
            self._gyro_step = None
            self._last_gyro_support = -math.inf
        affine, inliers = cv2.estimateAffinePartial2D(
            old, new, method=cv2.RANSAC, ransacReprojThreshold=1.5)
        if affine is None or inliers is None or not np.isfinite(affine).all():
            return None
        if not self._supported(old, inliers.ravel() != 0, gray.shape):
            return None
        angle = math.atan2(affine[1, 0], affine[0, 0])
        center = (np.array(gray.shape[::-1])-1)/2
        shift = affine[:, :2] @ center + affine[:, 2]-center
        if (not 0.95 <= math.hypot(affine[0, 0], affine[1, 0]) <= 1.05
                or abs(angle) > math.radians(10) or np.linalg.norm(shift) > min(gray.shape)*0.2):
            return None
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

    def _bounded_transform(self, rotation, shift):
        """Limit rotation, then clip XY analytically within the source image."""
        vector = cv2.Rodrigues(rotation)[0]

        def source(amount):
            r = cv2.Rodrigues(vector*amount)[0]
            inverse = self._k @ r.T @ self._ki
            return r, inverse, self._corners @ inverse.T

        rotation, inverse, rays = source(1.)
        if np.all((rays - inverse[:, :2] @ shift) @ self._planes.T >= 1e-7):
            correction = self._k @ rotation @ self._ki
            correction[:2] += shift[:, None]*correction[2]
            return self._crop @ correction, correction, rotation
        if np.any(rays @ self._planes.T < 1e-7):
            low, high = 0., 1.
            for _ in range(12):
                middle = (low+high)/2
                if np.all(source(middle)[2] @ self._planes.T >= 1e-7):
                    low = middle
                else:
                    high = middle
            rotation, inverse, rays = source(low)
        applied = np.zeros(2)
        for axis in range(2):
            # Each source border gives a linear inequality in this displacement.
            slope = inverse[:, axis] @ self._planes.T
            margin = rays @ self._planes.T - 1e-7
            low = np.max(margin[:, slope < -1e-12]/slope[slope < -1e-12], initial=-np.inf)
            high = np.min(margin[:, slope > 1e-12]/slope[slope > 1e-12], initial=np.inf)
            applied[axis] = np.clip(shift[axis], low, high)
            rays -= applied[axis]*inverse[:, axis]
        correction = self._k @ rotation @ self._ki
        correction[:2] += applied[:, None]*correction[2]
        return self._crop @ correction, correction, rotation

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
        return self._bounded_transform(rotation, shift*keep)

    def process(self, color, depth, stamp, *, capture_stamp=None):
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
        self._accepted_gyro = self._gyro_step = None
        self._depth_used = False
        if not continuous:
            self._shape = (h, w)
            self._prepare_camera(self._shape)
            self._reset()
            self._last_gyro_support = -math.inf
            motion = np.zeros(3)
        else:
            if self._calibrated_k and self._capture_stamp is not None:
                self._gyro_step = self.gyro.rotation(self._capture_stamp, capture_stamp)
            try:
                motion = self._motion(gray, ratio)
                if self._accepted_gyro is not None:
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
        matrix, self._correction, self._rotation = self._filter(motion, capture_dt if continuous else 1/30)
        destination_k = matrix @ self._k @ self._rotation.T
        # One inverse map combines crop, XY residual and physical 3D rotation.
        mapx, mapy = cv2.initUndistortRectifyMap(
            self._k, None, self._rotation, destination_k, (w, h), cv2.CV_32FC1)
        output = cv2.remap(color, mapx, mapy, cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT)
        output_depth = None
        if depth is not None:
            output_depth = cv2.remap(depth, mapx, mapy, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT)
            if self._calibrated_k and not np.allclose(self._rotation[2], [0, 0, 1], atol=1e-8):
                # Reproject optical Z too; warping unchanged Z16 under pitch/yaw
                # would attach incorrect ranges to the stabilized RGB pixels.
                factor = (self._rotation[2, 0]*(np.rint(mapx)-self._k[0, 2])/self._k[0, 0]
                          + self._rotation[2, 1]*(np.rint(mapy)-self._k[1, 2])/self._k[1, 1]
                          + self._rotation[2, 2])
                output_depth = np.clip(
                    np.rint(output_depth.astype(np.float32)*factor), 0, 65535).astype(np.uint16)
        self._previous, self._stamp, self._capture_stamp = gray, stamp, capture_stamp
        self._previous_depth = (cv2.resize(depth, gray.shape[::-1], interpolation=cv2.INTER_NEAREST)
                                if depth is not None else None)
        mode = ("rgbd" if self._depth_used else "rgb") + ("_imu" if self._accepted_gyro is not None else "")
        self.status = {"mode": mode, "imu_calibrated": self.imu_calibrated}
        return output, output_depth

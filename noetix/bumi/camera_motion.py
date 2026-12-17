"""One D435i pipeline. Only globally timed gyro data can assist RGB preview."""
import math
import threading
from collections import deque

import numpy as np


class RealSenseCapture:
    _NATIVE = ('hardware_clock', 'global_time')
    _ERRORS = (AttributeError, RuntimeError, TypeError, ValueError, OverflowError)
    _HISTORY, _MAX_GAP = 2., .25

    def __init__(self, rs):
        self.rs, self.pipeline = rs, rs.pipeline()
        self._lock = threading.Lock()
        self._samples = deque(maxlen=1024)
        self._queue = self._profile = self._rotation = None
        self._clock, self._fallback = 'not_requested', 'gyro_unavailable'
        self._clear_epoch()
        self.motion_status = self._status('not_started')

    @property
    def gyro_enabled(self):
        return self._rotation is not None

    def _status(self, cause):
        return dict(imu_source='d435i' if self.gyro_enabled else 'none', imu_capture=cause,
                    imu_domain=self._domain or 'unknown', imu_clock=self._clock)

    def _config(self, gyro=False):
        rs = self.rs
        config = rs.config()
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        if gyro:
            config.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, 200)
        return config

    def _request_global_time(self):
        try:
            option = self.rs.option.global_time_enabled
            sensors = self._profile.get_device().query_sensors()
        except Exception:
            return 'global_time_api_unavailable'
        streams = self.rs.stream
        relevant = (streams.color, streams.depth, streams.gyro)
        outcomes = set()
        for sensor in sensors:
            try:
                if not any(p.stream_type() in relevant for p in sensor.get_stream_profiles()):
                    continue
                if sensor.supports(option):
                    sensor.set_option(option, 1.)
                    outcomes.add('requested')
                else:
                    outcomes.add('unsupported')
            except Exception:
                outcomes.add('request_failed')
        if 'requested' in outcomes and len(outcomes) > 1:
            return 'global_time_partial'
        if 'request_failed' in outcomes:
            return 'global_time_request_failed'
        return 'global_time_' + next(iter(outcomes), 'sensors_unavailable')

    def start(self):
        if self._profile is not None:
            return self._profile
        self._fallback = 'gyro_start_failed'
        try:
            self._queue = self.rs.frame_queue(1, keep_frames=True)
            self._profile = self.pipeline.start(self._config(gyro=True), self._on_frame)
            self._fallback = 'gyro_extrinsics_failed'
            gyro = self._profile.get_stream(self.rs.stream.gyro)
            color = self._profile.get_stream(self.rs.stream.color)
            # The SDK returns a column-major rotation from gyro to RGB axes.
            rot = np.asarray(gyro.get_extrinsics_to(color).rotation, float).reshape(3, 3).T
            if (not np.allclose(rot @ rot.T, np.eye(3), atol=.02, rtol=0)
                    or abs(np.linalg.det(rot)-1) > .02):
                raise ValueError('invalid gyro extrinsics')
            self._clock = self._request_global_time()
            with self._lock:
                self._rotation = rot
                self.motion_status = self._status('gyro_pending')
        except Exception:
            # A failed optional gyro must leave the original video path usable.
            self._queue = self._profile = None
            try:
                self.pipeline.stop()
            except Exception:
                pass
            self.motion_status = self._status(self._fallback)
            self._profile = self.pipeline.start(self._config())
        return self._profile

    def stop(self):
        with self._lock:
            self._queue = self._rotation = None
            self._clear_epoch()
            self.motion_status = self._status('stopped')
        if self._profile is not None:
            self._profile = None
            self.pipeline.stop()

    def wait_for_frames(self, timeout_ms=1000):
        if self._queue is None:
            return self.pipeline.wait_for_frames(timeout_ms=timeout_ms)
        return self._queue.wait_for_frame(timeout_ms).as_frameset()

    def _clear_samples(self):
        self._samples.clear()
        self._last_gyro = None
        self._imu_reset = True

    def _clear_epoch(self):
        self._clear_samples()
        self.visual_stamp = self._domain = self._gyro_domain = None

    @staticmethod
    def _time(frame):
        stamp = float(frame.get_timestamp())/1000
        if not 0 < stamp < 1e11:
            raise ValueError('invalid capture timestamp')
        return stamp, str(frame.get_frame_timestamp_domain()).rsplit('.', 1)[-1].lower()

    def _on_frame(self, frame):
        try:
            if frame.is_frameset():
                queue = self._queue
                if queue is not None:
                    queue.enqueue(frame)
                return
            if not frame.is_motion_frame() or frame.get_profile().stream_type() != self.rs.stream.gyro:
                return
            stamp, domain = self._time(frame)
            data = frame.as_motion_frame().get_motion_data()
            rate = (float(data.x), float(data.y), float(data.z))
            if not math.hypot(*rate) <= 30:
                return
            with self._lock:
                if not self.gyro_enabled:
                    return
                if domain != self._gyro_domain:
                    self._clear_samples()
                    self._gyro_domain = domain
                if domain != 'global_time' or self._domain not in (None, domain):
                    return
                # A single late/future sample must not advance the ordering watermark.
                if (self.visual_stamp is not None and not
                        self.visual_stamp-self._HISTORY <= stamp <= self.visual_stamp+self._MAX_GAP):
                    return
                if self._last_gyro is not None:
                    if stamp <= self._last_gyro:
                        return
                    if stamp-self._last_gyro > self._MAX_GAP:
                        self._clear_samples()
                self._samples.append((stamp, (self._rotation @ rate).tolist()))
                self._last_gyro = stamp
        except self._ERRORS:
            return

    def _exposure(self, frame, stamp):
        try:
            keys = self.rs.frame_metadata_value
            a, b = keys.sensor_timestamp, keys.frame_timestamp
            if frame.supports_frame_metadata(a) and frame.supports_frame_metadata(b):
                delta = (float(frame.get_frame_metadata(a))-float(frame.get_frame_metadata(b)))/1e6
                if -.1 <= delta <= 0 and stamp+delta > 0:
                    return stamp+delta
        except self._ERRORS:
            pass
        return None

    def motion_for(self, color_frame):
        """Separate RGB time for visual continuity from the exposure midpoint for gyro."""
        try:
            rgb, domain = self._time(color_frame)
        except self._ERRORS:
            with self._lock:
                self._clear_epoch()
                self.motion_status = dict(imu_source='none', imu_capture='invalid_color_timestamp',
                                          imu_domain='unknown', imu_reset=True)
            return None, [], True
        exposure = self._exposure(color_frame, rgb) if domain in self._NATIVE else None
        stamp = exposure or rgb
        with self._lock:
            reset = self.visual_stamp is None or self._domain != domain or not 0 < rgb-self.visual_stamp <= .5
            if reset and self.visual_stamp is not None:
                self._clear_samples()
            self._domain, self.visual_stamp = domain, rgb
            packets = []
            if not self.gyro_enabled:
                cause = self._fallback
            elif domain not in self._NATIVE:
                cause = 'unsupported_timestamp_domain'
            elif domain != 'global_time':
                cause = 'waiting_global_time'
            elif exposure is None:
                cause = 'exposure_time_unknown'
            elif self._gyro_domain not in (None, domain):
                cause = 'gyro_domain_mismatch'
            else:
                for t, rate in self._samples:
                    if stamp-self._HISTORY <= t <= stamp+self._MAX_GAP:
                        packets.append(dict(stamp_ns=max(1, round(t*1e9)), angular_vel=rate))
                    elif t > stamp+self._MAX_GAP:
                        self._last_gyro = packets[-1]['stamp_ns']/1e9 if packets else None
                cause = 'ready' if packets else 'gyro_pending'
            self._samples.clear()
            if cause not in ('ready', 'gyro_pending'):
                self._last_gyro = None
            self.motion_status = dict(self._status(cause), imu_samples=len(packets),
                                      imu_reset=reset or self._imu_reset or not packets)
            self._imu_reset = not packets
            return stamp, packets, reset

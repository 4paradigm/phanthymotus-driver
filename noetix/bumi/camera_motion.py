"""Independent D435i and body gyro samples in the RGB optical frame."""
import json
import math
import threading
from collections import deque

import numpy as np


if __package__:
    from .camera_specs import frame_time
    from .visual_odometry_contract import finite
else:
    from camera_specs import frame_time
    from visual_odometry_contract import finite


class CameraMotion:
    """Only gyro frames use a callback. Never change the video timestamp domain."""
    _NATIVE = ('hardware_clock', 'global_time')
    _ERRORS = (AttributeError, RuntimeError, TypeError, ValueError, OverflowError)
    _HISTORY, _MAX_GAP = 2., .25

    def __init__(self, rs, profile, body_from_camera=None, *, body_time_offset_s=0.0):
        self.rs, self._profile = rs, profile
        self._lock = threading.Lock()
        self._samples = deque(maxlen=1024)
        self._body_to_camera = None if body_from_camera is None else np.asarray(body_from_camera)[:3, :3].T
        self._body_messages = deque(maxlen=4)
        self._body_lock = threading.Lock()
        self._body_active = False
        self._requested_enabled = None
        self._body_offset = body_time_offset_s
        self._release, self._rotation = (), None
        self._fallback = 'gyro_unavailable'
        self.motion_status = dict(d435i_capture='not_started', body_capture='disabled',
                                  imu_capture='not_started', imu_reset=True)
        self._clear_epoch()

    @property
    def gyro_enabled(self):
        return self._rotation is not None

    @property
    def requested_enabled(self):
        return self._requested_enabled

    @property
    def body_active(self):
        return self._body_active

    @body_active.setter
    def body_active(self, enabled):
        with self._lock:
            self._body_active = enabled

    def set_gyro(self, enabled, *, subscribe_body=None, release_body=None):
        if enabled == self._requested_enabled or (not enabled and self._requested_enabled is None):
            return
        self._requested_enabled = enabled
        if not enabled:
            self._stop_gyro(release_body)
            return
        rs = self.rs
        self._fallback = 'gyro_unavailable'
        try:
            device = self._profile.get_device()
            sensor, gyro = next((s, p) for s in device.query_sensors() for p in s.get_stream_profiles()
                                if p.stream_type() == rs.stream.gyro and p.fps() == 200
                                and p.format() == rs.format.motion_xyz32f)
            self._fallback = 'gyro_extrinsics_failed'
            color = self._profile.get_stream(rs.stream.color)
            # The SDK returns a column-major rotation from gyro to RGB axes.
            rot = np.asarray(gyro.get_extrinsics_to(color).rotation, float).reshape(3, 3).T
            if (not np.allclose(rot @ rot.T, np.eye(3), atol=.02, rtol=0)
                    or abs(np.linalg.det(rot)-1) > .02):
                raise ValueError('invalid gyro extrinsics')
            self._fallback = 'gyro_start_failed'
            sensor.open(gyro)
            self._release = (sensor.stop, sensor.close)
            sensor.start(self._on_frame)
            with self._lock:
                self._rotation = rot
        except Exception:
            # A D435i fault must not discard body messages or unsubscribe ROS.
            with self._lock:
                callbacks, self._release = self._release, ()
                self._rotation = None
                self._clear_camera()
            self._release_camera(callbacks)
        # ROS entities belong to the capture thread that spins the node. The
        # subscription callback only enqueues JSON; the preview worker parses it.
        if self._body_to_camera is not None and subscribe_body is not None:
            try:
                subscribe_body(self.on_body)
                self.body_active = True
            except Exception as exc:
                print(f"[camera_subprocess] body IMU unavailable: {exc}", flush=True)

    def _stop_gyro(self, release_body=None):
        if not (self._release or self.body_active) and release_body is None:
            return
        with self._lock:
            callbacks, self._release = self._release, ()
            self._rotation, self._body_active = None, False
            self._clear_epoch()
        if release_body is not None:
            release_body()
        self._release_camera(callbacks)

    @staticmethod
    def _release_camera(callbacks):
        # stop() may wait for a callback that needs the lock.
        for release in callbacks:
            try:
                release()
            except RuntimeError:
                pass

    def _clear_camera(self):
        self._samples.clear()
        self._last_gyro = -math.inf
        self._imu_reset = True

    def _clear_epoch(self):
        self._clear_camera()
        with self._body_lock:
            self._body_messages.clear()
        self._body_received_ns = 0
        self._body_duplicates = 0
        self._body_signature, self._last_body = None, -math.inf
        self.visual_stamp = self._domain = self._gyro_domain = None

    @staticmethod
    def _time(frame):
        ms, domain = frame_time(frame)
        stamp = ms/1000
        if not 0 < stamp < 1e11:
            raise ValueError('invalid capture timestamp')
        return stamp, domain.lower()

    def _on_frame(self, frame):
        try:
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
                    self._clear_camera()
                    self._gyro_domain = domain
                if domain != 'global_time' or self._domain not in (None, domain):
                    return
                # A single late/future sample must not advance the ordering watermark.
                if (self.visual_stamp is not None and not
                        self.visual_stamp-self._HISTORY <= stamp <= self.visual_stamp+self._MAX_GAP):
                    return
                if stamp <= self._last_gyro:
                    return
                if self._last_gyro > 0 and stamp-self._last_gyro > self._MAX_GAP:
                    self._clear_camera()
                self._samples.append((stamp, self._rotation @ rate))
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

    def on_body(self, msg):
        # The capture loop spins ROS. Decode only on the preview worker.
        with self._body_lock:
            if self.body_active:
                self._body_messages.append(msg.data)

    def _body_motion(self, rgb, stamp, host_stamp_ns):
        packets = []
        with self._body_lock:
            messages = list(self._body_messages)
            self._body_messages.clear()
        for raw in messages:
            try:
                data = json.loads(raw)
                ns = data['stamp_ns']
                if type(ns) is not int or ns <= 0 or data['timestamp_source'] != 'read_completion':
                    continue
                # The SDK has no hardware IMU sample clock. Align fresh reads to
                # the mapped RGB host time; a measured offset accounts for the
                # remaining transport/read delay. It cannot make this hardware-synced.
                t = rgb+(ns-host_stamp_ns)/1e9+self._body_offset
                if t <= self._last_body:
                    continue
                rate = finite(data['angular_vel'], 3)
                q = finite(data['quaternion'], 4)
                if not .99 <= math.hypot(*q) <= 1.01 or math.hypot(*rate) > 30:
                    continue
            except (KeyError, TypeError, ValueError, OverflowError, RecursionError):
                self._body_received_ns = 0
                continue
            self._body_received_ns = ns
            # State polls an SDK cache. A repeat describes an unknown sample age,
            # not a fresh angular-velocity observation, so never integrate it.
            if (q, rate) == self._body_signature:
                self._body_duplicates += 1
                continue
            self._body_signature, self._last_body = (q, rate), t
            # Reads are irregular and late. Only a bounded interval can be
            # integrated; never pretend a new read covers the whole 50 ms period.
            if not -.05 <= stamp-t <= .1:
                continue
            packets.append((t, self._body_to_camera @ rate))
        return packets

    def motion_for(self, color_frame, host_stamp_ns=None):
        """Separate RGB time for visual continuity from the exposure midpoint for gyro."""
        try:
            rgb, domain = self._time(color_frame)
        except self._ERRORS:
            with self._lock:
                self._clear_epoch()
                self.motion_status = dict(imu_capture='invalid_color_timestamp', imu_reset=True)
            return None, [], [], True
        exposure = self._exposure(color_frame, rgb) if domain in self._NATIVE else None
        stamp = exposure or rgb
        with self._lock:
            reset = self.visual_stamp is None or self._domain != domain or not 0 < rgb-self.visual_stamp <= .5
            if reset and self.visual_stamp is not None:
                self._clear_epoch()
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
                packets = [sample for sample in self._samples
                           if stamp-self._HISTORY <= sample[0] <= stamp+self._MAX_GAP]
                if self._last_gyro > stamp+self._MAX_GAP:
                    self._last_gyro = packets[-1][0] if packets else -math.inf
                cause = 'ready' if packets else 'gyro_pending'
            self._samples.clear()
            if cause not in ('ready', 'gyro_pending'):
                self._last_gyro = -math.inf
            camera_reset = reset or self._imu_reset or (self.gyro_enabled and not packets)
            self._imu_reset = self.gyro_enabled and not packets

        # Do not block the 200 Hz SDK callback while parsing the 20 Hz state.
        body = self._body_motion(rgb, stamp, host_stamp_ns) if self.body_active and host_stamp_ns else []
        if self.body_active:
            body_capture = 'ready' if 0 < host_stamp_ns-self._body_received_ns <= 150_000_000 else 'body_pending'
        else:
            body_capture = 'disabled'
        self.motion_status = dict(
            d435i_capture=cause, body_capture=body_capture,
            imu_capture='ready' if body or packets else cause, imu_domain=domain,
            imu_calibrated=self.gyro_enabled, imu_samples=len(packets)+len(body),
            imu_reset=camera_reset, body_offset_ms=round(1000*self._body_offset, 1),
            body_duplicate_reads=self._body_duplicates)
        return stamp, packets, body, reset

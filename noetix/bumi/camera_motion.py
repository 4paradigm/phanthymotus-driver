"""Keep D435i gyro samples at their native rate beside the original RGB-D.

Only the preview consumes motion data. No host-arrival clock mapping or image
processing happens here; callback delivery retains the SDK RGB-D frameset.
"""
from __future__ import annotations

import math
import threading
from collections import deque


class RealSenseCapture:
    """One pipeline, with optional camera gyro and a latest-video queue."""

    _NATIVE_DOMAINS = ("hardware_clock", "global_time")
    _MAX_GYRO_GAP = 0.25
    _MAX_FRAME_GAP = 0.5
    _HISTORY = 2.0

    def __init__(self, rs):
        self.rs = rs
        self.pipeline = rs.pipeline()
        self.gyro_enabled = False
        self.motion_status = {"imu_source": "none", "imu_capture": "not_started",
                              "imu_domain": "unknown"}
        self._lock = threading.Lock()
        self._samples = deque(maxlen=1024)
        self._queue = self._profile = self._rotation = None
        self._running = self._callback_active = False
        self._domain = self._sample_domain = None
        self._last_color = self._last_gyro = None
        self._visual_stamp = None
        self._gyro_domain_seen = self._fusion_cause = None
        self._pending_imu_reset = True
        self._fallback_cause = "gyro_unavailable"
        self._clock_status = "not_requested"

    def _config(self, gyro=False):
        config = self.rs.config()
        config.enable_stream(self.rs.stream.color, 640, 480, self.rs.format.bgr8, 30)
        config.enable_stream(self.rs.stream.depth, 640, 480, self.rs.format.z16, 30)
        if gyro:
            config.enable_stream(self.rs.stream.gyro, self.rs.format.motion_xyz32f, 200)
        return config

    @staticmethod
    def _optical_rotation(extrinsics):
        values = tuple(float(value) for value in extrinsics.rotation)
        if len(values) != 9 or not all(math.isfinite(value) for value in values):
            raise ValueError("invalid gyro-to-color rotation")
        # rs2_extrinsics.rotation is column-major, including its Python binding.
        rows = tuple(tuple(values[row + 3*col] for col in range(3))
                     for row in range(3))
        for row in range(3):
            for col in range(3):
                dot = sum(rows[row][axis]*rows[col][axis] for axis in range(3))
                if abs(dot - (1.0 if row == col else 0.0)) > 0.02:
                    raise ValueError("gyro-to-color rotation is not orthonormal")
        determinant = (rows[0][0]*(rows[1][1]*rows[2][2]-rows[1][2]*rows[2][1])
                       - rows[0][1]*(rows[1][0]*rows[2][2]-rows[1][2]*rows[2][0])
                       + rows[0][2]*(rows[1][0]*rows[2][1]-rows[1][1]*rows[2][0]))
        if abs(determinant-1.0) > 0.02:
            raise ValueError("gyro-to-color rotation is not right handed")
        return rows

    def _request_global_time(self):
        """Request the SDK common clock without making it a video dependency."""
        try:
            option = self.rs.option.global_time_enabled
            sensors = self._profile.get_device().query_sensors()
        except Exception:
            return "global_time_api_unavailable"
        requested = relevant = failed = unsupported = 0
        streams = (self.rs.stream.color, self.rs.stream.depth, self.rs.stream.gyro)
        for sensor in sensors:
            try:
                if not any(profile.stream_type() in streams
                           for profile in sensor.get_stream_profiles()):
                    continue
                relevant += 1
                if not sensor.supports(option):
                    unsupported += 1
                    continue
                sensor.set_option(option, 1.0)
                requested += 1
            except Exception:
                failed += 1
        if requested and requested == relevant and not failed:
            return "global_time_requested"
        if requested:
            return "global_time_partial"
        if failed:
            return "global_time_request_failed"
        if unsupported:
            return "global_time_unsupported"
        return "global_time_sensors_unavailable"

    def start(self):
        if self._running:
            return self._profile
        phase = "gyro_start_failed"
        try:
            config = self._config(gyro=True)
            self._queue = self.rs.frame_queue(1, keep_frames=True)
            self._callback_active = True
            self._profile = self.pipeline.start(config, self._on_frame)
            self._running = True
            phase = "gyro_extrinsics_failed"
            gyro = self._profile.get_stream(self.rs.stream.gyro)
            color = self._profile.get_stream(self.rs.stream.color)
            rotation = self._optical_rotation(gyro.get_extrinsics_to(color))
            # This changes SDK timestamp domains during warmup. Domain changes
            # below reset history; raw hardware-clock names do not establish
            # a common RGB/IMU epoch. No arrival-time offset is estimated here.
            self._clock_status = self._request_global_time()
            with self._lock:
                self._rotation = rotation
                self.gyro_enabled = True
                self.motion_status = {"imu_source": "d435i", "imu_capture": "gyro_pending",
                                      "imu_domain": "unknown",
                                      "imu_clock": self._clock_status}
            return self._profile
        except Exception:
            # Failed optional motion must not take down the original video.
            self._callback_active = False
            self.gyro_enabled = False
            try:
                self.pipeline.stop()
            except Exception:
                pass
            self._running = False
            with self._lock:
                self._clear_epoch()
                self._rotation = None
                self._fallback_cause = phase
                self.motion_status = {"imu_source": "none", "imu_capture": phase,
                                      "imu_domain": "unknown"}
            self._queue = None
            self._profile = self.pipeline.start(self._config())
            self._running = True
            return self._profile

    def stop(self):
        with self._lock:
            self._callback_active = self.gyro_enabled = False
        try:
            if self._running:
                self.pipeline.stop()
        finally:
            self._running = False
            with self._lock:
                self._clear_epoch()
                self._rotation = None
                self.motion_status = {"imu_source": "none", "imu_capture": "stopped",
                                      "imu_domain": "unknown"}

    def wait_for_frames(self, timeout_ms=1000):
        if self._callback_active:
            return self._queue.wait_for_frame(timeout_ms).as_frameset()
        return self.pipeline.wait_for_frames(timeout_ms=timeout_ms)

    @property
    def visual_stamp(self):
        """Current RGB SDK time before optional exposure-midpoint correction."""
        return self._visual_stamp

    def _clear_epoch(self):
        """Caller holds the lock; subsequent preview integration must restart."""
        self._samples.clear()
        self._domain = self._sample_domain = None
        self._last_color = self._last_gyro = None
        self._visual_stamp = None
        self._gyro_domain_seen = self._fusion_cause = None
        self._pending_imu_reset = True

    def _frame_domain(self, frame):
        value = frame.get_frame_timestamp_domain()
        domains = getattr(self.rs, "timestamp_domain", None)
        for name in (*self._NATIVE_DOMAINS, "system_time"):
            member = getattr(domains, name, None)
            if member is not None and value == member:
                return name
        return str(value).rsplit(".", 1)[-1].lower()

    @staticmethod
    def _frame_seconds(frame):
        stamp = float(frame.get_timestamp()) / 1000.0
        if not math.isfinite(stamp) or not 0 < stamp < 1e11:
            raise ValueError("invalid capture timestamp")
        return stamp

    def _on_frame(self, frame):
        # SDK callbacks can run concurrently on different sensor threads.
        try:
            if frame.is_frameset():
                with self._lock:
                    queue = self._queue if self._callback_active else None
                if queue is not None:
                    queue.enqueue(frame)
                return
            if not frame.is_motion_frame() or not self.gyro_enabled:
                return
            if frame.get_profile().stream_type() != self.rs.stream.gyro:
                return
            stamp = self._frame_seconds(frame)
            domain = self._frame_domain(frame)
            data = frame.as_motion_frame().get_motion_data()
            values = tuple(float(value) for value in (data.x, data.y, data.z))
            if (not all(math.isfinite(value) for value in values)
                    or math.hypot(*values) > 30):
                return
            with self._lock:
                if not self.gyro_enabled or self._rotation is None:
                    return
                if (domain not in self._NATIVE_DOMAINS
                        or (self._domain is not None and domain != self._domain)):
                    if self._gyro_domain_seen != domain or self._samples:
                        self._pending_imu_reset = True
                    self._gyro_domain_seen = domain
                    self._samples.clear()
                    self._last_gyro = self._sample_domain = None
                    return
                self._gyro_domain_seen = domain
                # Reject isolated future/stale samples before they can advance
                # the ordering watermark. RGB establishes the clock epoch.
                if (self._last_color is not None
                        and not self._last_color-self._HISTORY <= stamp
                        <= self._last_color+self._MAX_GYRO_GAP):
                    return
                if self._sample_domain != domain:
                    self._samples.clear()
                    self._last_gyro = None
                    self._sample_domain = domain
                if self._last_gyro is not None:
                    if stamp <= self._last_gyro:
                        return  # Duplicate/out-of-order packets do not reset epochs.
                    if stamp-self._last_gyro > self._MAX_GYRO_GAP:
                        self._samples.clear()
                        self._pending_imu_reset = True
                optical = tuple(sum(row[axis]*values[axis] for axis in range(3))
                                for row in self._rotation)
                self._samples.append((stamp, optical))
                self._last_gyro = stamp
        except (AttributeError, RuntimeError, TypeError, ValueError, OverflowError):
            return

    def _exposure_midpoint(self, frame, stamp, domain):
        if domain not in self._NATIVE_DOMAINS:
            return stamp, False
        try:
            metadata = self.rs.frame_metadata_value
            sensor_key, frame_key = metadata.sensor_timestamp, metadata.frame_timestamp
            if (frame.supports_frame_metadata(sensor_key)
                    and frame.supports_frame_metadata(frame_key)):
                delta = (float(frame.get_frame_metadata(sensor_key))
                         - float(frame.get_frame_metadata(frame_key))) / 1e6
                # Keep the SDK clock domain; metadata itself is hardware time.
                if math.isfinite(delta) and -0.1 <= delta <= 0 and stamp+delta > 0:
                    return stamp+delta, True
        except (AttributeError, RuntimeError, TypeError, ValueError, OverflowError):
            pass
        return stamp, False

    def motion_for(self, color_frame):
        """Return (exposure seconds or None, optical gyro packets, RGB reset).

        ``visual_stamp`` keeps the uncorrected RGB time for visual continuity.
        ``motion_status['imu_reset']`` clears only inertial history; optional
        motion failures must not discard the preview's visual path or crop.
        """
        try:
            domain = self._frame_domain(color_frame)
            visual_stamp = self._frame_seconds(color_frame)
            stamp, exposure_known = self._exposure_midpoint(
                color_frame, visual_stamp, domain)
        except (AttributeError, RuntimeError, TypeError, ValueError, OverflowError):
            with self._lock:
                self._clear_epoch()
                self.motion_status = {"imu_source": "none",
                                      "imu_capture": "invalid_color_timestamp",
                                      "imu_domain": "unknown", "imu_reset": True}
            return None, [], True
        with self._lock:
            reset = False
            imu_reset = self._pending_imu_reset
            if self._domain != domain:
                if self._domain is not None or self._sample_domain != domain:
                    self._samples.clear()
                    self._last_gyro = self._sample_domain = None
                self._last_color = None
                self._domain = domain
                reset = True
            if (self._last_color is not None
                    and not 0 < visual_stamp-self._last_color <= self._MAX_FRAME_GAP):
                self._samples.clear()
                self._last_gyro = self._sample_domain = None
                reset = True
            self._last_color = self._visual_stamp = visual_stamp
            imu_reset |= reset
            self._pending_imu_reset = False
            packets = []
            if not self.gyro_enabled:
                cause = self._fallback_cause
            elif domain not in self._NATIVE_DOMAINS:
                cause = "unsupported_timestamp_domain"
            elif domain != "global_time":
                cause = "waiting_global_time"
            elif not exposure_known:
                cause = "exposure_time_unknown"
            elif (self._gyro_domain_seen is not None
                  and self._gyro_domain_seen != domain):
                cause = "gyro_domain_mismatch"
            else:
                cause = "ready"
            if cause == "ready":
                while self._samples:
                    sample_stamp, optical = self._samples.popleft()
                    if stamp-self._HISTORY <= sample_stamp <= stamp+self._MAX_GYRO_GAP:
                        packets.append({"stamp_ns": max(1, round(sample_stamp*1e9)),
                                        "angular_vel": list(optical)})
                    elif sample_stamp > stamp+self._MAX_GYRO_GAP:
                        # A pre-first-RGB outlier must not poison future ordering.
                        self._last_gyro = (packets[-1]["stamp_ns"]/1e9
                                           if packets else None)
                if not packets:
                    cause = "gyro_pending"
            if cause != "ready":
                if cause != "gyro_pending":
                    self._samples.clear()
                    self._last_gyro = self._sample_domain = None
                imu_reset = True
            elif self._fusion_cause != "ready":
                # Fresh packets after a fallback cannot inherit earlier visual
                # support or be integrated across the unavailable interval.
                imu_reset = True
            self._fusion_cause = cause
            self.motion_status = {"imu_source": "d435i" if self.gyro_enabled else "none",
                                  "imu_capture": cause, "imu_domain": domain,
                                  "imu_samples": len(packets),
                                  "imu_clock": self._clock_status,
                                  "imu_reset": imu_reset}
            return stamp, packets, reset

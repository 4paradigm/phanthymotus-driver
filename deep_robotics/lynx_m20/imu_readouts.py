"""Optional, individually wired processors for the M20 driver's IMU JSON stream."""

from __future__ import annotations

import json
import math
import threading
import time
from collections import deque

from common.vendor_runtime import tool


def _vector(data, field, axes="xyz"):
    # An unknown covariance (all zero) still allows a measurement. A negative
    # first entry marks an unavailable estimate, even for a plausible placeholder.
    cov = data[field + "_covariance"]
    if not isinstance(cov, list) or len(cov) != 9 or _number(cov[0]) < 0:
        raise ValueError("unavailable IMU estimate")
    return tuple(_number(data[field][axis]) for axis in axes)


def _number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("expected a finite number")
    return value


def _tilt(data, history):
    x, y, z, w = _vector(data, "orientation", "xyzw")
    norm = math.hypot(x, y, z, w)
    if not 0.99 <= norm <= 1.01:
        raise ValueError("invalid quaternion norm")
    # Angle between the sensor and reference Z axes; independent of yaw and q sign.
    return {"tilt_deg": math.degrees(2 * math.atan2(math.hypot(x, y), math.hypot(z, w)))}


def _rotation(data, history):
    speed = math.hypot(*_vector(data, "angular_velocity"))
    return {"magnitude_rad_s": speed, "magnitude_deg_s": _number(math.degrees(speed))}


def _interval(data, history):
    header = data["header"]
    frame, stamp = header["frame_id"], header["stamp"]
    sec, ns = stamp["sec"], stamp["nanosec"]
    if (not isinstance(frame, str) or not frame.strip() or len(frame) > 255
            or type(sec) is not int or not 0 <= sec < 2**31
            or type(ns) is not int or not 0 <= ns < 1_000_000_000 or not (sec or ns)):
        raise ValueError("missing frame or invalid IMU source stamp")
    now = sec * 1_000_000_000 + ns
    previous = history.get("stamp") if frame == history.get("frame") else None
    history.update(frame=frame, stamp=now)
    return now - previous if previous is not None else None


def _cadence(data, history):
    dt = _interval(data, history)
    if dt is None:
        return {"state": "first_in_frame", "interval_ms": None, "source_rate_hz": None}
    state = "duplicate" if dt == 0 else "clock_reversed" if dt < 0 else "interval"
    return {"state": state, "interval_ms": dt / 1e6, "source_rate_hz": 1e9 / dt if dt > 0 else None}


def _variation(data, history):
    sample = _vector(data, "linear_acceleration")
    dt = _interval(data, history)
    if dt is None or not 0 < dt <= 500_000_000:
        history["window"] = deque(maxlen=16)
    window = history["window"]
    window.append(sample)
    size = len(window)
    rms = None
    if size >= 2:
        mean = [math.fsum(axis) / size for axis in zip(*window)]
        deviations = ((v - m) / math.sqrt(size) for row in window for v, m in zip(row, mean))
        rms = _number(math.hypot(*deviations))
    return {"rms_m_s2": rms, "window_samples": size, "frame_id": history["frame"]}


READOUTS = {
    "imu_stamp_cadence": (_cadence, "IMU 源时间戳间隔与采样频率，标记重复和倒退"),
    "imu_rotation_rate": (_rotation, "IMU 三轴角速度合量，单位 rad/s 和 °/s"),
    "imu_accel_variation": (_variation, "IMU 最近 16 帧三轴加速度去均值后的合成均方根，单位 m/s²"),
    "imu_tilt": (_tilt, "IMU 传感器 Z 轴相对参考 Z 轴的倾角，单位度"),
}


class ImuReadout:
    """Subscribe only while this card is running. Each instance owns its history."""

    def __init__(self, core, source, name):
        self.core, self.source, self.name = core, source, name
        self.compute, self.description = READOUTS[name]
        self.output = source.rsplit("/", 1)[0] + "/" + name
        self._lifecycle = threading.Lock()
        self._lock = threading.RLock()
        self._subscription = self._publisher = None
        self._generation = 0
        self._closed = False
        self._history = {}
        self._last = self._result = self._error = None
        self._samples = self._invalid = self._failed = 0

    def _port(self):
        return {"format": "data/json", "topic": self.output}

    def get_tool(self):
        schema = {"type": "object", "properties": {
            "action": {"type": "string", "enum": ["start", "stop", "info", "read", "configure"]},
            "instance_id": {"type": "string"},
            "input_topic": {"type": "string", "description": "连接本机 imu 卡的输出"},
            "input_topics": {"type": "array", "items": {"type": "string"}, "minItems": 1, "maxItems": 1},
        }}
        return tool(self.name, "processor", self.description, schema,
                    topic_in=[{"format": "data/json", "desc": "imu"}], topic_out=[self._port()])

    def start(self):
        """Bundle startup only advertises the card. Canvas supplies the wire later."""

    def _check_wire(self, args, required):
        single, many = "input_topic" in args, "input_topics" in args
        if not required and not many and (not single or args["input_topic"] == ""):
            return
        if (not (single or many) or (single and args["input_topic"] != self.source)
                or (many and args["input_topics"] != [self.source])):
            raise ValueError(f"connect exactly one imu input from {self.source}")

    def _info(self, read=False):
        with self._lock:
            age = None if self._last is None else time.monotonic() - self._last
            active = self._subscription is not None
            status = ("idle" if not active else "error" if self._error else "waiting_for_data"
                      if age is None else "stale" if age > 5 else "fresh")
            info = {"active": active, "state": "idle" if not active else "error" if self._error else "running",
                    "data_status": status, "age_s": age, "sample_count": self._samples,
                    "invalid_sample_count": self._invalid, "publish_error_count": self._failed,
                    "last_error": self._error, "source_topic": self.source,
                    "topic_out": [self._port()]}
            if read:
                info["result"] = self._result if status == "fresh" else None
            return info

    def _begin(self):
        with self._lifecycle, self._lock:
            if self._closed:
                raise RuntimeError("IMU card closed")
            if self._subscription is not None:
                return self._info()
            from std_msgs.msg import String

            self._generation += 1
            epoch = self._generation
            pub = self.core.create_publisher(String, self.output, 5)
            try:
                sub = self.core.create_subscription(
                    String, self.source, lambda msg: self._receive(epoch, msg, String), 10)
            except BaseException:
                self.core.destroy_publisher(pub)
                raise
            self._publisher, self._subscription = pub, sub
            self._samples = self._invalid = self._failed = 0
            return self._info()

    def _receive(self, epoch, message, string_type):
        with self._lock:
            if self._subscription is None or epoch != self._generation:
                return
            try:
                if not isinstance(message.data, str) or len(message.data) > 65536:
                    raise ValueError("invalid IMU payload")
                result = self.compute(json.loads(message.data), self._history)
                out = string_type()
                out.data = json.dumps({"card": self.name, "source_card": "imu", "result": result},
                                      allow_nan=False, separators=(",", ":"))
            except (KeyError, TypeError, ValueError, ArithmeticError, RecursionError, AttributeError):
                self._invalid += 1
                self._error = "invalid_imu_sample"
                self._history.clear()
                return
            try:
                self._publisher.publish(out)
            except Exception:
                self._failed += 1
                self._error = "output_publish_failed"
                self._history.clear()
                return
            self._samples += 1
            self._last, self._result, self._error = time.monotonic(), result, None

    def _end(self, close=False):
        with self._lifecycle:
            with self._lock:
                self._closed |= close
                self._generation += 1
                sub, pub = self._subscription, self._publisher
                self._subscription = self._publisher = None
                self._last = self._result = self._error = None
                self._history.clear()
            # Never wait for middleware teardown while holding the callback lock.
            try:
                if sub is not None:
                    self.core.destroy_subscription(sub)
            finally:
                if pub is not None:
                    self.core.destroy_publisher(pub)
            return self._info()

    def stop(self):
        self._end(close=True)

    def dispatch(self, action, args):
        if action == "stop":
            return self._end()
        if action not in ("start", "info", "read", "configure", self.name):
            raise ValueError("unsupported IMU processor action")
        self._check_wire(args, required=action == "start")
        return self._begin() if action == "start" else self._info(read=action in ("read", self.name))

"""Read-only Lynx M20 Pro vibration spectra from native Imu timestamps."""
import json
import threading
import time
from collections import deque

import numpy as np

from common.vendor_runtime import action_schema, tool

SECOND = 1_000_000_000
TOPIC = "/lynx_m20/body_spectrum/state"


def compensate(msg):
    """Subtract world +Z specific force expressed in the IMU frame."""
    if msg.orientation_covariance[0] < 0 or msg.linear_acceleration_covariance[0] < 0:
        return None
    a, q = msg.linear_acceleration, msg.orientation
    acc = np.array([a.x, a.y, a.z], dtype=float)
    quat = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = np.linalg.norm(quat)
    if not .9 <= norm <= 1.1 or not np.isfinite(acc).all():
        return None
    x, y, z, w = quat / norm
    return acc - 9.80665 * np.array([2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)])


class Spectrum:
    def __init__(self):
        self.rows = deque(maxlen=8192)
        self.start_ns = self.last_ns = self.frame = self.latest = None

    def add(self, msg):
        stamp = msg.header.stamp
        now = stamp.sec * SECOND + stamp.nanosec
        if (self.frame != msg.header.frame_id or self.last_ns is None
                or now < self.last_ns or now - self.last_ns >= SECOND):
            self.rows.clear()
            self.frame = msg.header.frame_id
            self.start_ns = now
            self.latest = None
        elif now == self.last_ns:
            return None
        self.last_ns = now
        self.rows.append((now, compensate(msg)))
        if now < self.start_ns + 2 * SECOND:
            return None
        self.latest = self._estimate()
        self.start_ns += SECOND
        while self.rows and self.rows[0][0] < self.start_ns:
            self.rows.popleft()
        return self.latest

    def _estimate(self):
        # Half-open window. Use all arrival stamps for cadence, even invalid poses.
        rows = [(t - self.start_ns, a) for t, a in self.rows
                if t < self.start_ns + 2 * SECOND]
        if len(rows) < 8:
            return None
        gaps = np.diff([t for t, _ in rows])
        # Median identifies missed ticks. Average over the full span to avoid
        # bias from periodic timestamp quantization or asymmetric jitter.
        ticks = np.maximum(1, np.rint(gaps / np.median(gaps)))
        dt = gaps.sum() / ticks.sum()
        n = round(2 * SECOND / dt)
        if not 8 <= n < self.rows.maxlen:
            return None
        good = [(t, a) for t, a in rows if a is not None]
        # Count occupied sample slots only once, then interpolate timing jitter.
        occupied = {min(n-1, round(t*n/(2*SECOND))) for t, _ in good}
        ratio = len(occupied) / n
        if ratio < .95:
            return None
        times, values = zip(*good)
        grid = np.arange(n) * (2 * SECOND / n)
        data = np.array([np.interp(grid, times, axis) for axis in zip(*values)])
        window = np.hanning(n)
        fs = n / 2
        power = abs(np.fft.rfft(data * window))**2 / (fs * np.dot(window, window))
        power[:, 1:(n+1)//2] *= 2
        if not np.isfinite(power).all():
            return None
        return dict(start_ns=self.start_ns, end_ns=self.start_ns + 2 * SECOND,
                    frame_id=self.frame, sample_rate_hz=fs, valid_ratio=ratio,
                    frequency_hz=np.fft.rfftfreq(n, 1/fs).tolist(),
                    psd=dict(zip("xyz", power.tolist())), unit="(m/s^2)^2/Hz")


class SpectrumPlugin:
    def __init__(self, nodes, config):
        from std_msgs.msg import String

        self.robot = nodes.robot
        self.source = config.get("topics", {}).get("imu", "/IMU")
        self.publisher = nodes.core.create_publisher(String, TOPIC, 10)
        self.message = String
        self.lock = threading.Lock()
        self.subscription = None
        self.running = False
        self.spectrum = Spectrum()
        self.updated = 0.

    def get_tool(self):
        return tool("body_spectrum", "sensor", "M20 Pro three-axis acceleration PSD",
                    action_schema({
                        "info": ([], "Read source and publication state"),
                        "start": ([], "Enable PSD publication"),
                        "stop": ([], "Pause PSD publication"),
                        "snapshot": ([], "Read latest valid two-second spectrum"),
                    }, {}), topic_out=[{"topic": TOPIC, "format": "data/json"}])

    def start(self):
        from sensor_msgs.msg import Imu
        from rclpy.qos import qos_profile_sensor_data

        if self.subscription is None:
            self.subscription = self.robot.create_subscription(
                Imu, self.source, self.receive, qos_profile_sensor_data)

    def stop(self):
        if self.subscription is not None:
            self.robot.destroy_subscription(self.subscription)
            self.subscription = None
        with self.lock:
            self.spectrum = Spectrum()

    def receive(self, msg):
        with self.lock:
            result = self.spectrum.add(msg)
            if result is not None:
                self.updated = time.monotonic()
                if self.running:
                    self.publisher.publish(self.message(data=json.dumps(result, allow_nan=False)))

    def dispatch(self, action, args):
        with self.lock:
            if action == "snapshot":
                if self.spectrum.latest is None or time.monotonic() - self.updated > 2:
                    return {"state": "unavailable"}
                return {"state": "ready", **self.spectrum.latest}
            if action in ("start", "stop"):
                self.running = action == "start"
            elif action == "info":
                return {"state": "running" if self.running else "ready",
                        "source": self.source, "topic_out": self.get_tool()["topic_out"]}
            else:
                raise ValueError("Unknown body_spectrum action")
            return {"state": "running" if self.running else "idle", "source": self.source,
                    "topic_out": self.get_tool()["topic_out"]}

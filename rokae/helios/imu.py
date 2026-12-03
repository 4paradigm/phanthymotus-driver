"""Publish the head and chest Gemini 335Lg IMUs through one read-only Sensor card."""

import json
import math
import multiprocessing as mp
import queue
import re
import threading
import time

from common.vendor_runtime import tool
from .imu_orbbec import IMU_HZ, capture


IMU_PUBLISH_HZ = 10
SDK_DIR = "/opt/orbbec-sdk"  # Baked into the image by the Dockerfile.
SIDES = ("head", "chest")


def rpy(orientation):
    """Roll, pitch, yaw in radians from an XYZW quaternion."""
    x, y, z, w = orientation
    return [math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))]


class _ImuStream:
    """One capture worker and its latest sample."""

    def __init__(self, uid, directory, frame_id):
        self.uid, self.directory, self.frame_id = uid, directory, frame_id
        self.lock = threading.RLock()
        self.thread = None
        self.stop_capture = threading.Event()
        self.received = self.sample = self.device_stamp = None
        self.error = None
        self.worker_context = mp.get_context("spawn")

    def payload(self):
        """The same IMU fields as the other robots' `state/imu`, plus stream status."""
        with self.lock:
            age = None if self.received is None else time.monotonic() - self.received
            if self.thread is None or self.stop_capture.is_set():
                state = "idle"
            elif self.error:
                state = "reconnecting"
            elif age is None:
                state = "waiting"
            else:
                state = "online" if age < 1 else "stale"
            accel, gyro, orientation = self.sample if state == "online" else (None, None, None)
            return {
                # XYZW from the filter; [w, x, y, z] like the other robots' IMUs.
                "quaternion": None if orientation is None else [orientation[3], *orientation[:3]],
                "gyroscope": None if gyro is None else list(gyro),
                "accelerometer": None if accel is None else list(accel),
                "rpy": None if orientation is None else rpy(orientation),
                "frame_id": self.frame_id,
                "device_stamp_us": self.device_stamp if state == "online" else None,
                "state": state,
                "error": self.error,
            }

    def start(self):
        with self.lock:
            previous = self.thread if self.stop_capture.is_set() else None
        if previous is not None:
            previous.join(timeout=3)
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                if self.stop_capture.is_set():
                    raise RuntimeError("camera is still stopping")
                return
            self.stop_capture = threading.Event()
            self.received = self.sample = self.device_stamp = self.error = None
            self.thread = threading.Thread(target=self.run, name=self.frame_id, daemon=True)
            self.thread.start()

    def stop(self):
        with self.lock:
            self.stop_capture.set()
            self.received = self.sample = self.device_stamp = self.error = None

    def join(self):
        if self.thread:
            self.thread.join(timeout=5)

    def publish_frame(self, received, stamp, data):
        with self.lock:
            if self.stop_capture.is_set() or time.monotonic() - received >= 1:
                return
            self.received, self.device_stamp, self.sample = received, stamp, data
            self.error = None

    def run_capture(self):
        child_stop = self.worker_context.Event()
        output = self.worker_context.Queue(maxsize=1)
        child = self.worker_context.Process(
            target=capture, args=(self.directory, self.uid, child_stop, output), daemon=True)
        try:
            child.start()
            deadline = time.monotonic() + 12
            while not self.stop_capture.is_set():
                if time.monotonic() >= deadline:
                    raise TimeoutError("no fresh camera frames")
                try:
                    item = output.get(timeout=.2)
                except queue.Empty:
                    if not child.is_alive():
                        raise RuntimeError(f"camera capture exited ({child.exitcode})")
                    continue
                if item[0] == "error":
                    raise RuntimeError(item[1])
                self.publish_frame(*item[1:])
                deadline = time.monotonic() + 4
        finally:
            child_stop.set()
            if child.pid is not None:
                child.join(timeout=1.5)
                if child.is_alive():
                    child.kill()
                    child.join(timeout=1)
            output.close()

    def run(self):
        while not self.stop_capture.is_set():
            try:
                self.run_capture()
            except (OSError, RuntimeError, ValueError) as exc:
                # OSError includes capture timeouts, so a stalled camera also retries.
                with self.lock:
                    if self.stop_capture.is_set():
                        return
                    self.error = str(exc)[:300]
                    self.received = self.sample = self.device_stamp = None
                self.stop_capture.wait(3)


class HeliosImu:
    PREFIX = "imu"
    DESCRIPTION = (
        "Helios head and chest camera IMUs, published on state/imu/head and state/imu/chest "
        "with the same fields as other robots' IMUs: quaternion [w,x,y,z], gyroscope rad/s, "
        "accelerometer m/s² and rpy rad, each in its own camera frame. "
        f"Sampled at {IMU_HZ} Hz per camera and published at about {IMU_PUBLISH_HZ} Hz. "
        "Roll and pitch follow gravity. Yaw starts at zero and can drift. Quaternion and rpy "
        "are null until the filter initialises. While the card is running, a stale camera keeps "
        "publishing status with null measurements. Stopping the card ends publication on both topics."
    )

    def __init__(self, config, namespace, ros2, sdk_dir=SDK_DIR):
        self.ros2 = ros2
        self.configuration_error = None
        cameras = config.get("imu_cameras", {})
        frame_ids = {side: cameras.get(side, {}).get("frame_id") for side in SIDES}
        try:
            uids = {side: camera_uid(cameras.get(side, {}).get("uid"), side) for side in SIDES}
            if uids["head"] == uids["chest"]:
                raise ValueError("head and chest IMU must use different cameras")
            for side, frame_id in frame_ids.items():
                if not isinstance(frame_id, str) or not frame_id.strip():
                    raise ValueError(f"imu_cameras.{side}.frame_id must be a non-empty string")
        except ValueError as exc:
            self.configuration_error = str(exc)
            uids = dict.fromkeys(SIDES, "")
        self.streams = {side: _ImuStream(uids[side], sdk_dir, frame_ids[side]) for side in SIDES}
        self.topics = [{"topic": f"/{namespace}/state/imu/{side}", "format": "data/json"} for side in SIDES]
        self.lifecycle_lock = threading.Lock()
        self.publishing = False
        self.node = self.message_type = None
        self.publishers = {}
        self.closed = False

    def get_tool(self):
        return tool(self.PREFIX, "sensor", self.DESCRIPTION,
                    {"type": "object", "properties": {
                        "action": {"type": "string", "enum": ["start", "stop", "info"]}}},
                    topic_out=self.topics)

    def dispatch(self, action, args):
        if action == "start":
            return self.start_capture()
        if action == "stop":
            with self.lifecycle_lock:
                self.publishing = False
                for stream in self.streams.values():
                    stream.stop()
            return {"state": "idle"}
        if action == "info":
            return {**self.get_tool(), **self.payload()}
        if action in ("read", self.PREFIX):
            return {**self.payload(), "topic_out": self.topics}
        return None

    def payload(self):
        return {side: stream.payload() for side, stream in self.streams.items()}

    def publish_status(self):
        for side, sample in self.payload().items():
            msg = self.message_type()
            msg.data = json.dumps(sample, allow_nan=False)
            self.publishers[side].publish(msg)

    def publish_if_active(self):
        with self.lifecycle_lock:
            if self.publishing:
                self.publish_status()

    def start(self):
        pass  # Core starts camera capture with the card, not with the driver.

    def create_publisher(self):
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        node = Node("helios_camera_imu", context=self.ros2.ctx_core, start_parameter_services=False)
        try:
            publishers = {side: node.create_publisher(String, topic["topic"], qos_profile_sensor_data)
                          for side, topic in zip(SIDES, self.topics)}
            node.create_timer(1 / IMU_PUBLISH_HZ, self.publish_if_active)
            self.ros2.executor_core.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        self.node, self.publishers, self.message_type = node, publishers, String

    def start_capture(self):
        with self.lifecycle_lock:
            if self.closed:
                return {"state": "error", "message": "IMU driver is stopping"}
            if self.configuration_error:
                return {"state": "error", "message": self.configuration_error}
            if self.node is None:
                self.create_publisher()
            try:
                for stream in self.streams.values():
                    stream.start()
                self.publishing = True
            except RuntimeError as exc:
                self.publishing = False
                for stream in self.streams.values():
                    stream.stop()
                return {"state": "error", "message": str(exc)}
            return {"state": "running"}

    def stop(self):
        with self.lifecycle_lock:
            self.closed = True
            self.publishing = False
            for stream in self.streams.values():
                stream.stop()
            if self.node is not None:
                self.ros2.executor_core.remove_node(self.node)
                self.node.destroy_node()
                self.node = self.message_type = None
                self.publishers = {}
        for stream in self.streams.values():
            stream.join()


def camera_uid(value, side):
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", value):
        raise ValueError(f"imu_cameras.{side}.uid must name the camera's GMSL2 link")
    return value

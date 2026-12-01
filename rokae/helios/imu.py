"""Publish the head and chest Gemini 335Lg IMUs through one read-only Sensor card."""

import json
import multiprocessing as mp
import os
from pathlib import Path
import queue
import re
import threading
import time

from common.vendor_runtime import tool
from .imu_orbbec import IMU_HZ, capture


IMU_PUBLISH_HZ = 10
IMU_FIELDS = {**{f"accel_{axis}_m_s2": None for axis in "xyz"},
              **{f"gyro_{axis}_rad_s": None for axis in "xyz"},
              **{f"orientation_{axis}": None for axis in "xyzw"},
              "orientation_source": None,
              "orientation_reference": None}


class _ImuStream:
    """One capture worker and its latest sample."""

    def __init__(self, serial, directory, frame_id, uid=""):
        self.serial, self.directory, self.uid = serial, directory, uid
        self.frame_id = frame_id
        self.lock = threading.RLock()
        self.thread = None
        self.stop_capture = threading.Event()
        self.received = self.values = self.device_stamp = None
        self.error = None
        self.count = 0
        self.worker_context = mp.get_context("spawn")

    def payload(self):
        with self.lock:
            age = None if self.received is None else time.monotonic() - self.received
            if not (self.serial or self.uid):
                state = "unconfigured"
            elif self.thread is None or self.stop_capture.is_set():
                state = "idle"
            elif self.error:
                state = "reconnecting"
            elif age is None:
                state = "waiting"
            else:
                state = "online" if age < 1 else "stale"
            result = {"state": state, "available": state == "online",
                      "frame_id": self.frame_id, "frame_count": self.count,
                      "age_ms": None if age is None else round(age * 1000),
                      "device_stamp_us": self.device_stamp if state == "online" else None,
                      "error": self.error}
            result.update(IMU_FIELDS)
            if state == "online":
                result.update(self.values)
            return result

    def start(self):
        with self.lock:
            if not (self.serial or self.uid):
                return
            previous = self.thread if self.stop_capture.is_set() else None
        if previous is not None:
            previous.join(timeout=3)
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                if self.stop_capture.is_set():
                    raise RuntimeError("camera is still stopping")
                return
            self.stop_capture = threading.Event()
            self.received = self.values = self.device_stamp = self.error = None
            self.count = 0
            self.thread = threading.Thread(target=self.run, name=self.frame_id, daemon=True)
            self.thread.start()

    def stop(self):
        with self.lock:
            self.stop_capture.set()
            self.received = self.values = self.device_stamp = self.error = None

    def join(self):
        if self.thread:
            self.thread.join(timeout=5)

    def publish_frame(self, received, stamp, data):
        with self.lock:
            if self.stop_capture.is_set() or time.monotonic() - received >= 1:
                return
            self.received, self.device_stamp = received, stamp
            self.count += 1
            self.error = None
            accel, gyro, orientation = data
            self.values = {**{f"accel_{axis}_m_s2": v for axis, v in zip("xyz", accel)},
                           **{f"gyro_{axis}_rad_s": v for axis, v in zip("xyz", gyro)}}
            if orientation is not None:
                self.values.update({f"orientation_{axis}": v for axis, v in zip("xyzw", orientation)})
                self.values["orientation_source"] = "accel_gyro_fusion"
                self.values["orientation_reference"] = "gravity_up_initial_heading"

    def run_capture(self):
        child_stop = self.worker_context.Event()
        output = self.worker_context.Queue(maxsize=1)
        child = self.worker_context.Process(
            target=capture, args=(self.directory, self.serial, self.uid, child_stop, output), daemon=True)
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
                    self.received = self.values = self.device_stamp = None
                self.stop_capture.wait(3)


class HeliosImu:
    PREFIX = "imu"
    TOPIC_PATH = "state/imu"
    DESCRIPTION = (
        "Helios 头部和胸部相机 IMU，各自在相机坐标系下输出三轴加速度（m/s²）、"
        "三轴角速度（rad/s）和估算姿态四元数（XYZW）。"
        f"各以 {IMU_HZ} Hz 采集，合并为约 {IMU_PUBLISH_HZ} Hz 的 JSON 流。"
        "head_ 和 chest_ 分别标识头部和胸部，两颗相机各自计时。"
        "横滚和俯仰参考重力，偏航以初始化航向为零点，随时间可能漂移。"
        "初始化完成前四元数留空，停流或过期时清空测量值。"
    )
    SAMPLE_FIELDS = ("state", "available", "frame_id", "frame_count", "age_ms",
                     "device_stamp_us", "error", *IMU_FIELDS)

    def __init__(self, namespace, ros2):
        self.ros2 = ros2
        self.directory = Path(os.getenv("HELIOS_ORBBEC_SDK_DIR", "/opt/orbbec-sdk"))
        self.configuration_error = None
        try:
            head_serial = camera_identifier("HELIOS_ORBBEC_HEAD_IMU_SERIAL")
            chest_serial = camera_identifier("HELIOS_ORBBEC_IMU_SERIAL")
            head_uid = camera_identifier("HELIOS_ORBBEC_HEAD_IMU_UID", "gmsl2-0")
            chest_uid = camera_identifier("HELIOS_ORBBEC_CHEST_IMU_UID", "gmsl2-2")
            if bool(head_serial) != bool(chest_serial):
                raise ValueError("set both camera serial overrides or leave both empty")
            if (head_serial or head_uid) == (chest_serial or chest_uid):
                raise ValueError("head and chest IMU must use different cameras")
        except ValueError as exc:
            self.configuration_error = str(exc)
            head_serial = chest_serial = head_uid = chest_uid = ""
        self.head = _ImuStream(
            head_serial, self.directory,
            os.getenv("HELIOS_ORBBEC_HEAD_IMU_FRAME_ID", "helios_gemini_head_imu_frame"), head_uid)
        self.chest = _ImuStream(
            chest_serial, self.directory,
            os.getenv("HELIOS_ORBBEC_IMU_FRAME_ID", "helios_gemini_imu_frame"), chest_uid)
        self.topics = [{"topic": f"/{namespace}/{self.TOPIC_PATH}", "format": "data/json"}]
        self.lifecycle_lock = threading.Lock()
        self.publishing = False
        self.node = self.publisher = self.message_type = None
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
                self.head.stop()
                self.chest.stop()
                if self.publisher is not None:
                    self.publish_status()
            return {"state": "idle"}
        if action == "info":
            return {**self.get_tool(), **self.payload()}
        if action in ("read", self.PREFIX):
            return self.payload()
        return None

    def payload(self):
        head, chest = self.head.payload(), self.chest.payload()
        # Retain the original chest keys for existing ROS and MCP consumers.
        return {
            **{f"{side}_{key}": sample[key]
               for side, sample in (("head", head), ("chest", chest))
               for key in self.SAMPLE_FIELDS},
            **chest,
            "timestamp_ms": int(time.time() * 1000),
            "source_hz": IMU_HZ,
            "publish_hz": IMU_PUBLISH_HZ,
            "topic_out": self.topics,
        }

    def publish_status(self):
        msg = self.message_type()
        msg.data = json.dumps(self.payload(), allow_nan=False)
        self.publisher.publish(msg)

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
            publisher = node.create_publisher(String, self.topics[0]["topic"], qos_profile_sensor_data)
            node.create_timer(1 / IMU_PUBLISH_HZ, self.publish_if_active)
            self.ros2.executor_core.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        self.node, self.publisher, self.message_type = node, publisher, String

    def start_capture(self):
        with self.lifecycle_lock:
            if self.closed:
                return {"state": "error", "message": "IMU driver is stopping"}
            if self.configuration_error:
                return {"state": "error", "message": self.configuration_error}
            if not all((self.directory / file).is_file() for file in
                       ("libOrbbecSDK.so.2.9.3", "OrbbecSDKConfig.xml")):
                return {"state": "error", "message": "Orbbec SDK 2.9.3 is missing from the configured mount"}
            if self.node is None:
                self.create_publisher()
            try:
                self.head.start()
                self.chest.start()
                self.publishing = True
            except RuntimeError as exc:
                self.publishing = False
                self.head.stop()
                self.chest.stop()
                return {"state": "error", "message": str(exc)}
            return {"state": "running"}

    def stop(self):
        with self.lifecycle_lock:
            self.closed = True
            self.publishing = False
            self.head.stop()
            self.chest.stop()
            if self.node is not None:
                self.ros2.executor_core.remove_node(self.node)
                self.node.destroy_node()
                self.node = self.publisher = self.message_type = None
        self.head.join()
        self.chest.join()


def camera_identifier(name, default=""):
    value = os.getenv(name, "").strip() or default
    if value and not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", value):
        raise ValueError(f"invalid {name}")
    return value

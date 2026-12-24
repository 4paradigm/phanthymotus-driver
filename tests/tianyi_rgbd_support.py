"""Shared offline ROS/TF stubs and loaders for Tianyi RGB-D unit tests."""
from __future__ import annotations

import importlib.util
from pathlib import Path
import queue
import sys
import threading
from types import SimpleNamespace as NS

import pytest

TIANYI_DIR = Path(__file__).resolve().parents[1] / "x-humanoid/tianyi2.0"


def load_tianyi_module(filename: str, module_name: str):
    path = TIANYI_DIR / filename
    spec = importlib.util.spec_from_file_location(module_name, path)
    module = importlib.util.module_from_spec(spec)
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(TIANYI_DIR.parents[1]))
        patch.syspath_prepend(str(TIANYI_DIR))
        spec.loader.exec_module(module)
    return module


def camera_info_msg(focal=400, distortion=None, frame="optical", width=640, height=480):
    return NS(
        width=width,
        height=height,
        k=[focal, 0, width / 2, 0, focal, height / 2, 0, 0, 1],
        d=distortion or [0.0] * 5,
        distortion_model="plumb_bob",
        header=NS(frame_id=frame),
    )


def imu_motion_msg(stamp: int, frame="gyro_optical", xyz=(1.0, 2.0, 3.0)):
    return NS(
        header=NS(frame_id=frame, stamp=NS(sec=stamp // 10**9, nanosec=stamp % 10**9)),
        angular_velocity=NS(x=xyz[0], y=xyz[1], z=xyz[2]),
        linear_acceleration=NS(x=xyz[0], y=xyz[1], z=xyz[2]),
        orientation_covariance=[-1.0] + [0.0] * 8,
    )


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class CallbackExecutor:
    def __init__(self, context):
        self.context = context
        self.nodes = []
        self.stopped = threading.Event()
        self.error = None
        self.jobs = queue.Queue()

    def add_node(self, node):
        self.nodes.append(node)
        node.executor = self

    def spin_once(self, timeout_sec):
        if self.error:
            raise RuntimeError(self.error)
        try:
            job = self.jobs.get(timeout=timeout_sec)
        except queue.Empty:
            return
        if job is not None:
            job()

    def wake(self):
        self.stopped.set()
        self.jobs.put(None)

    def shutdown(self, **kw):
        self.wake()


class CameraContext:
    def __init__(self):
        self.callbacks = []
        self.closed = False

    def on_shutdown(self, callback):
        self.callbacks.append(callback)

    def ok(self):
        return not self.closed

    def try_shutdown(self):
        if not self.closed:
            self.closed = True
            for callback in self.callbacks:
                callback()


def install_fake_ros(monkeypatch, node_cls, buffer_cls, listener_cls=None, *, time_cls=None):
    monkeypatch.setitem(sys.modules, "rclpy.node", NS(Node=node_cls))
    monkeypatch.setitem(
        sys.modules,
        "rclpy.qos",
        NS(
            qos_profile_sensor_data=NS(depth=5),
            QoSProfile=lambda **kw: NS(**kw),
            ReliabilityPolicy=NS(BEST_EFFORT="best_effort"),
        ),
    )
    if time_cls is None:
        time_cls = NS(from_msg=lambda s: NS(nanoseconds=s.sec * 10**9 + s.nanosec))
    monkeypatch.setitem(sys.modules, "rclpy.time", NS(Time=time_cls))
    monkeypatch.setitem(
        sys.modules,
        "sensor_msgs.msg",
        NS(Image=object, CameraInfo=object, CompressedImage=object, Imu=object),
    )
    monkeypatch.setitem(sys.modules, "std_msgs.msg", NS(String=lambda **kw: NS(**kw)))
    monkeypatch.setitem(sys.modules, "rcl_interfaces.srv", NS(GetParameters=object))
    if listener_cls is None:
        listener_cls = lambda b, n: NS(buffer=b, node=n)
    monkeypatch.setitem(sys.modules, "tf2_ros", NS(Buffer=buffer_cls, TransformListener=listener_cls))
    monkeypatch.setitem(sys.modules, "rclpy", NS(init=lambda **kw: None))
    monkeypatch.setitem(sys.modules, "rclpy.context", NS(Context=CameraContext))
    monkeypatch.setitem(
        sys.modules,
        "rclpy.executors",
        NS(
            SingleThreadedExecutor=CallbackExecutor,
            MultiThreadedExecutor=lambda *, context, num_threads: CallbackExecutor(context),
            ExternalShutdownException=type("ExternalShutdownException", (Exception,), {}),
            ShutdownException=type("ShutdownException", (Exception,), {}),
        ),
    )

"""卡片 dispatch 必须驱动生命周期，而不是回答一个常量。

`state` / `motion_state` / `mic` / `camera` 的 start/stop/info 曾直接返回固定
字符串：画布点 stop 后子进程仍在跑，子进程崩了 info 仍报 running，点 start
也不会重启。这里用假 ROS / 假 SDK 锁住修复后的契约。
"""

import importlib.util
import subprocess as real_subprocess
import sys
import threading
import time
import types
from pathlib import Path

import pytest

BUMI_DIR = Path(__file__).resolve().parents[1]

PUBLISHED: dict[str, int] = {}


class FakeNode:
    def __init__(self, name="fake"):
        self.name = name

    def create_publisher(self, message_type, topic, qos):
        PUBLISHED.setdefault(topic, 0)

        def _publish(msg):
            PUBLISHED[topic] += 1

        return types.SimpleNamespace(publish=_publish)

    def create_subscription(self, *args, **kwargs):
        return None

    def create_timer(self, interval, callback):
        return None

    def get_clock(self):
        return types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(nanoseconds=time.time_ns()))

    def get_logger(self):
        return types.SimpleNamespace(
            warn=lambda msg: None, info=lambda msg: None, error=lambda msg: None)


class FakeProc:
    instances: list = []

    def __init__(self, *args, **kwargs):
        self.returncode = None
        self.stdout = iter(())
        self.terminated = 0
        self.killed = 0
        FakeProc.instances.append(self)

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminated += 1
        self.returncode = -15

    def wait(self, timeout=None):
        return self.returncode

    def kill(self):
        self.killed += 1
        self.returncode = -9


class FakeHighCtrl:
    def get_imu_data(self):
        return types.SimpleNamespace(
            ori=[0.0, 0.0, 0.0, 1.0], angular_vel=[0.0, 0.0, 0.0],
            linear_acc=[0.0, 0.0, 9.81])

    def get_joint_state(self):
        return [types.SimpleNamespace(pos=0.0, vel=0.0, tau=0.0, temperature=31)
                for _ in range(21)]

    def get_mode(self):
        return 2

    def get_robot_bms_data(self):
        return types.SimpleNamespace(
            battery_soc=82, battery_soh=99, battery_temp=30, battery_alarm=0)


class FakeExecutor:
    def add_node(self, node):
        self.last = node


@pytest.fixture(autouse=True)
def _clean_slate():
    PUBLISHED.clear()
    FakeProc.instances.clear()
    yield
    PUBLISHED.clear()
    FakeProc.instances.clear()


def _load_device(monkeypatch):
    qos = types.ModuleType("rclpy.qos")
    qos.QoSProfile = lambda **kwargs: object()
    qos.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1)
    qos.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    qos.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)

    modules = {
        "rclpy": types.ModuleType("rclpy"),
        "rclpy.node": types.ModuleType("rclpy.node"),
        "rclpy.qos": qos,
        "std_msgs": types.ModuleType("std_msgs"),
        "std_msgs.msg": types.ModuleType("std_msgs.msg"),
        "audio_msgs": types.ModuleType("audio_msgs"),
        "audio_msgs.msg": types.ModuleType("audio_msgs.msg"),
        "sensor_msgs": types.ModuleType("sensor_msgs"),
        "sensor_msgs.msg": types.ModuleType("sensor_msgs.msg"),
    }
    modules["rclpy.node"].Node = FakeNode
    modules["rclpy"].init = lambda *args, **kwargs: None
    modules["std_msgs.msg"].String = type(
        "String", (), {"__init__": lambda self, data="": setattr(self, "data", data)})
    modules["audio_msgs.msg"].AudioChunk = type("AudioChunk", (), {})
    modules["audio_msgs.msg"].SoundDirection = type("SoundDirection", (), {})
    modules["sensor_msgs.msg"].CompressedImage = type("CompressedImage", (), {})
    modules["sensor_msgs.msg"].Image = type("Image", (), {})
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)

    monkeypatch.syspath_prepend(str(BUMI_DIR))
    spec = importlib.util.spec_from_file_location(
        "bumi_card_lifecycle_test", BUMI_DIR / "device.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # Only the launch/terminate surface is needed; the child's own behaviour is
    # covered by the subprocess-level tests.
    module.subprocess = types.SimpleNamespace(
        Popen=FakeProc, PIPE=-1, STDOUT=-2,
        TimeoutExpired=real_subprocess.TimeoutExpired)
    return module


# ── camera ──────────────────────────────────────────────────────────────────

def test_camera_start_is_idempotent(monkeypatch):
    dev = _load_device(monkeypatch)
    camera = dev.CameraPlugin({}, "robot", FakeExecutor())

    first = camera.dispatch("start", {})
    second = camera.dispatch("start", {})

    assert first["state"] == "running"
    assert second["state"] == "running"
    assert len(FakeProc.instances) == 1, "两次 start 不能开出两个采集进程"
    camera.stop()


def test_camera_stop_really_terminates_capture(monkeypatch):
    dev = _load_device(monkeypatch)
    camera = dev.CameraPlugin({}, "robot", FakeExecutor())
    camera.dispatch("start", {})
    proc = FakeProc.instances[0]

    result = camera.dispatch("stop", {})

    assert result["state"] == "idle"
    assert proc.terminated == 1
    assert camera.is_running() is False
    assert "reason" not in result, "主动停止不应被描述成崩溃"


def test_camera_info_reports_crashed_capture_as_idle(monkeypatch):
    dev = _load_device(monkeypatch)
    camera = dev.CameraPlugin({}, "robot", FakeExecutor())
    camera.dispatch("start", {})
    FakeProc.instances[0].returncode = 1        # 采集进程已被抢占/异常退出

    info = camera.dispatch("info", {"_tool_name": "camera"})

    assert info["state"] == "idle", "崩掉的采集进程不能再报 running"
    assert info["last_exit_code"] == 1
    assert info["reason"]
    assert info["topic_out"][0]["format"] == "image/jpeg"


def test_camera_start_relaunches_after_crash(monkeypatch):
    dev = _load_device(monkeypatch)
    camera = dev.CameraPlugin({}, "robot", FakeExecutor())
    camera.dispatch("start", {})
    FakeProc.instances[0].returncode = 1

    result = camera.dispatch("start", {})

    assert result["state"] == "running"
    assert len(FakeProc.instances) == 2, "崩溃后 start 必须重新拉起采集"
    camera.stop()


# ── mic ─────────────────────────────────────────────────────────────────────

def test_mic_start_launches_capture(monkeypatch):
    dev = _load_device(monkeypatch)
    mic = dev.MicPlugin({}, "robot", FakeExecutor(), media_ctrl=None)

    result = mic.dispatch("start", {})

    assert result["state"] == "running"
    assert len(FakeProc.instances) == 1, "start 不能只回一句话"
    assert result["topic_out"][0]["format"] == "audio/pcm-16k"
    mic.stop()


def test_mic_stop_really_terminates_capture(monkeypatch):
    dev = _load_device(monkeypatch)
    mic = dev.MicPlugin({}, "robot", FakeExecutor(), media_ctrl=None)
    mic.dispatch("start", {})
    proc = FakeProc.instances[0]

    result = mic.dispatch("stop", {})

    assert result["state"] == "idle"
    assert proc.terminated == 1
    assert mic.is_running() is False


def test_mic_info_after_crash_is_idle_with_exit_code(monkeypatch):
    dev = _load_device(monkeypatch)
    mic = dev.MicPlugin({}, "robot", FakeExecutor(), media_ctrl=None)
    mic.dispatch("start", {})
    FakeProc.instances[0].returncode = -9

    info = mic.dispatch("info", {})

    assert info["state"] == "idle"
    assert info["last_exit_code"] == -9


# ── state ───────────────────────────────────────────────────────────────────

def test_state_stop_halts_publishing(monkeypatch):
    dev = _load_device(monkeypatch)
    plugin = dev.StatePlugin({}, "robot", FakeExecutor(), FakeHighCtrl())

    assert plugin.dispatch("start", {})["state"] == "running"
    time.sleep(0.25)
    before = PUBLISHED.get("/robot/state/imu", 0)
    assert before > 0

    assert plugin.dispatch("stop", {})["state"] == "idle"
    frozen = PUBLISHED.get("/robot/state/imu", 0)
    time.sleep(0.25)

    assert PUBLISHED.get("/robot/state/imu", 0) == frozen, "stop 后仍在发布"


def test_state_start_is_idempotent(monkeypatch):
    dev = _load_device(monkeypatch)
    plugin = dev.StatePlugin({}, "robot", FakeExecutor(), FakeHighCtrl())

    plugin.dispatch("start", {})
    thread = plugin._node._thread
    plugin.dispatch("start", {})

    assert plugin._node._thread is thread, "重复 start 不能换掉轮询线程"
    assert sum(1 for t in threading.enumerate() if t.name == "bumi_state_poll") == 1
    plugin.dispatch("stop", {})


def test_state_info_is_idle_before_start(monkeypatch):
    dev = _load_device(monkeypatch)
    plugin = dev.StatePlugin({}, "robot", FakeExecutor(), FakeHighCtrl())

    assert plugin.dispatch("info", {})["state"] == "idle"


# ── motion_state ────────────────────────────────────────────────────────────

def test_motion_state_reports_real_lifecycle(monkeypatch):
    dev = _load_device(monkeypatch)
    plugin = dev.MotionStatePlugin({}, "robot", FakeExecutor(), FakeHighCtrl())

    assert plugin.dispatch("info", {})["state"] == "idle"
    assert plugin.dispatch("start", {})["state"] == "running"

    topic = plugin._node.topic
    time.sleep(0.25)
    before = PUBLISHED.get(topic, 0)
    assert before > 0

    assert plugin.dispatch("stop", {})["state"] == "idle"
    frozen = PUBLISHED.get(topic, 0)
    time.sleep(0.25)

    assert PUBLISHED.get(topic, 0) == frozen, "stop 后仍在发布"
    assert plugin.dispatch("info", {})["state"] == "idle"

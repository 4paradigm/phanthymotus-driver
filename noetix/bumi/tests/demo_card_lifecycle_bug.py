#!/usr/bin/env python3
"""演示 Bumi 设备层卡片的 dispatch 与真实生命周期脱节。

这不是单元测试，是用来在评审现场直接跑的取证脚本：它不读代码讲结论，
而是真的把卡片调到那个状态，然后打印"卡片回报了什么 / 实际发生了什么"。

    python noetix/bumi/tests/demo_card_lifecycle_bug.py

全部使用假 rclpy 与假 SDK，不需要真机、不需要 ROS、不需要相机。
退出码恒为 0：它给出的是当前代码的事实，不是断言。
"""

from __future__ import annotations

import importlib.util
import subprocess as real_subprocess
import sys
import threading
import time
import types
from pathlib import Path

BUMI_DIR = Path(__file__).resolve().parents[1]


# ── 假 ROS / 假 SDK ──────────────────────────────────────────────────────────

PUBLISHED: dict[str, int] = {}
PROCS: list = []


class FakeNode:
    def __init__(self, name="fake"):
        self.name = name

    def create_publisher(self, message_type, topic, qos):
        PUBLISHED.setdefault(topic, 0)

        def _publish(msg):
            PUBLISHED[topic] += 1

        return types.SimpleNamespace(publish=_publish)

    def create_subscription(self, message_type, topic, callback, qos):
        return types.SimpleNamespace(topic=topic)

    def create_timer(self, interval, callback):
        return types.SimpleNamespace(interval=interval)

    def get_clock(self):
        return types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(nanoseconds=time.time_ns()))

    def get_logger(self):
        return types.SimpleNamespace(
            warn=lambda msg: None, info=lambda msg: None, error=lambda msg: None)


class FakeProc:
    """假子进程：只有 poll/terminate/wait/kill 与可迭代的 stdout。"""

    def __init__(self, *args, **kwargs):
        self.returncode = None
        self.stdout = iter(())
        self.terminated = 0
        self.killed = 0
        PROCS.append(self)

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
    def __init__(self, imu_fails=False):
        self.imu_fails = imu_fails
        self.mode = 2

    def get_imu_data(self):
        if self.imu_fails:
            raise RuntimeError("IMU read timeout (simulated)")
        return types.SimpleNamespace(
            ori=[0.0, 0.0, 0.0, 1.0], angular_vel=[0.0, 0.0, 0.0],
            linear_acc=[0.0, 0.0, 9.81])

    def get_joint_state(self):
        return [types.SimpleNamespace(pos=0.0, vel=0.0, tau=0.0, temperature=31)
                for _ in range(21)]

    def get_mode(self):
        return self.mode

    def get_robot_bms_data(self):
        return types.SimpleNamespace(
            battery_soc=82, battery_soh=99, battery_temp=30, battery_alarm=0)


def _install_fake_modules() -> None:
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
        sys.modules.setdefault(name, module)


def _load_device():
    _install_fake_modules()
    sys.path.insert(0, str(BUMI_DIR))
    spec = importlib.util.spec_from_file_location("bumi_device_demo", BUMI_DIR / "device.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # 子进程整体替换：外壳真正要验证的是"有没有被 Popen 出来"，不是子进程内容。
    module.subprocess = types.SimpleNamespace(
        Popen=FakeProc, PIPE=-1, STDOUT=-2, DEVNULL=-3,
        TimeoutExpired=real_subprocess.TimeoutExpired)
    return module


class FakeExecutor:
    def add_node(self, node):
        self.last = node


ROWS: list[tuple[str, str, str, bool]] = []


def report(scenario, claimed, actual, lying):
    ROWS.append((scenario, claimed, actual, lying))
    verdict = "【说谎】" if lying else "【一致】"
    print(f"  {verdict} 卡片回报: {claimed}")
    print(f"        实际情况: {actual}")


# ── 场景 ────────────────────────────────────────────────────────────────────

def demo_camera(dev):
    print("\n[1] camera 卡：画布点 stop，采集进程会不会停？")
    plugin = dev.CameraPlugin({}, "robot", FakeExecutor())
    plugin.start()
    before = len(PROCS)
    running_before = plugin.is_running()
    print(f"  启动后: 已创建 {before} 个采集进程, is_running()={running_before}")

    result = plugin.dispatch("stop", {})
    report("camera.stop", str(result),
           f"is_running()={plugin.is_running()}，进程仍存活={PROCS[-1].poll() is None}",
           plugin.is_running())

    print("\n[2] camera 卡：采集进程崩了（被 RealSense 抢占 / OOM），卡片知道吗？")
    plugin.dispatch("start", {})       # 场景 1 已 stop，重新拉起一个运行中的相机
    PROCS[-1].returncode = 1          # 进程已死
    info = plugin.dispatch("info", {})
    # Snapshot before the next call: `start` relaunches and would otherwise
    # make this line read as if the crash state were still running.
    crashed_running = plugin.is_running()
    crashed_procs = len(PROCS)
    report("camera.info(crashed)", f"state={info.get('state')}",
           f"is_running()={crashed_running}，进程数={crashed_procs}，"
           f"last_exit_code={info.get('last_exit_code')}",
           info.get("state") == "running")

    started = plugin.dispatch("start", {})
    report("camera.start(crashed)", f"state={started.get('state')}",
           f"进程数={len(PROCS)}（新增 {len(PROCS) - crashed_procs}），"
           f"is_running()={plugin.is_running()}",
           not (started.get("state") == "running" and plugin.is_running()))


def demo_mic(dev):
    print("\n[3] mic 卡：画布点 start，采集真的开始了吗？")
    plugin = dev.MicPlugin({}, "robot", FakeExecutor(), media_ctrl=None)
    before = len(PROCS)
    result = plugin.dispatch("start", {})
    report("mic.start", f"state={result.get('state')}",
           f"新增采集进程 {len(PROCS) - before} 个，_proc={plugin._proc}",
           result.get("state") == "running" and plugin._proc is None)


def demo_state_stop(dev):
    print("\n[4] state 卡：画布点 stop，轮询线程与话题会不会停？")
    PUBLISHED.clear()
    high = FakeHighCtrl()
    plugin = dev.StatePlugin({}, "robot", FakeExecutor(), high)
    plugin.start()
    time.sleep(0.25)
    before = PUBLISHED.get("/robot/state/imu", 0)

    result = plugin.dispatch("stop", {})
    time.sleep(0.25)
    after = PUBLISHED.get("/robot/state/imu", 0)
    alive = plugin._node._thread is not None and plugin._node._thread.is_alive()
    report("state.stop", f"state={result.get('state')}",
           f"stop 后 IMU 又发布了 {after - before} 帧，轮询线程存活={alive}",
           (after - before) > 0)
    plugin.stop()


def demo_state_partial_failure(dev):
    print("\n[5] state 卡：只有 IMU 一路读失败，另外两路会怎样？")
    PUBLISHED.clear()
    high = FakeHighCtrl(imu_fails=True)
    plugin = dev.StatePlugin({}, "robot", FakeExecutor(), high)

    node = plugin._node
    node._running = True
    ticks = {"n": 0}
    real_sleep = time.sleep

    def fake_sleep(seconds):
        ticks["n"] += 1
        if ticks["n"] >= 2:
            node._running = False
        real_sleep(0)

    dev.time.sleep = fake_sleep
    try:
        node._poll_loop()
    finally:
        dev.time.sleep = real_sleep

    imu = PUBLISHED.get("/robot/state/imu", 0)
    joints = PUBLISHED.get("/robot/state/joints", 0)
    battery = PUBLISHED.get("/robot/state/battery", 0)
    total = imu + joints + battery
    print("  【已知·属于另一个 bug，本次不改】三路仍然共用一个 try：")
    print(f"         IMU={imu} 帧, joints={joints} 帧, battery={battery} 帧（合计 {total}）")


def demo_reference_cards(dev):
    print("\n[6] 对照组：已经写对的那张卡（vision_capture 的 stop 真会停）")
    print("  说明：speaker 的 dispatch 注释里记录过同一个坑 ——")
    print("  'an earlier revision answered start with a bare {\"state\":\"ready\"}")
    print("   ... the card showed running while the driver had no subscription at all'")
    print("  即：这个模式团队修过一次，只是没有回头修设备层这四张卡。")


def main() -> int:
    print("=" * 74)
    print("Bumi 卡片生命周期脱节 —— 现场取证")
    print("=" * 74)
    dev = _load_device()

    demo_camera(dev)
    demo_mic(dev)
    demo_state_stop(dev)
    demo_state_partial_failure(dev)
    demo_reference_cards(dev)

    print("\n" + "=" * 74)
    lying = sum(1 for row in ROWS if row[3])
    print(f"汇总（仅 bug#1：卡片生命周期）：{len(ROWS)} 项检查，"
          f"{lying} 项卡片回报与真实状态不一致")
    print("=" * 74)
    for scenario, claimed, actual, bad in ROWS:
        print(f"  {'X' if bad else 'OK':<3} {scenario:<24} {claimed}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

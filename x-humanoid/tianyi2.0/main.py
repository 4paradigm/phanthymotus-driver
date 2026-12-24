#!/usr/bin/env python3
"""
x-humanoid/tianyi2.0/main.py — 天轶2.0 Pro 设备 bundle 统一入口。

读取 config.yaml，按插件配置加载插件，聚合成一个 MCP HTTP server 对外暴露。
驱动启动时自动 start 所有插件，关闭时自动 stop。

双 Domain 模式：
  - domain 0: 订阅/发布到天轶本体控制器 (192.168.41.1)
  - domain 42: 发布传感器数据给 Agent Core

用法：
    python3 main.py

环境变量：
    CONFIG_PATH — config.yaml 路径（默认同目录下）
    SLAMTEC_URL — Slamtec底盘API地址（默认 http://192.168.11.1:1448）
"""

from __future__ import annotations

# Make every log line one atomic, control-character-free write, so concurrent
# writers cannot tear a Docker log record. Must run before anything prints.
try:
    from common import logsafe
    logsafe.install()
except ImportError as _e:  # running outside the container image
    import sys as _sys
    _sys.stderr.write(f"[bundle] logsafe unavailable ({_e}); stdout unprotected\n")


import json
import base64
import os
import queue as _queue
import re
import signal
import socket
import subprocess
import sys
import threading
import time

try:
    from common import lifecycle as _lifecycle
except ImportError:  # a checkout rather than the container image, where
    # common/ is copied in beside this file. Load-bearing, so it resolves the
    # repo root rather than degrading to a no-op the way logsafe does.
    import sys as _sys, pathlib as _pathlib
    _sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2]))
    from common import lifecycle as _lifecycle
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

# ── ACP: SSE event bus (thread-safe) ─────────────────────────────────────────

_sse_clients: list[_queue.Queue] = []
_sse_lock = threading.Lock()


def sse_push(event: dict):
    """线程安全地广播 SSE 事件到所有连接的客户端。"""
    data = json.dumps(event, ensure_ascii=False)
    with _sse_lock:
        dead = []
        for q in _sse_clients:
            try:
                q.put_nowait(data)
            except _queue.Full:
                dead.append(q)
        for q in dead:
            _sse_clients.remove(q)

import yaml

import rclpy
import rclpy.executors
from rclpy.context import Context


# ── Config ────────────────────────────────────────────────────────────────────

def _load_config() -> dict:
    config_path = os.environ.get("CONFIG_PATH", str(Path(__file__).parent / "config.yaml"))
    with open(config_path) as f:
        return yaml.safe_load(f)


def _ensure_lyre_audio_mode():
    """Switch host lyre service to audio mode (ASR + TTS, no dialogue) if not already."""
    _nsenter = ["nsenter", "-t", "1", "-m", "-u", "-i", "-n", "-p", "--"]
    target = "audio"
    try:
        result = subprocess.run(
            _nsenter + ["cat", "/home/nvidia/data/param/lyre_launch_mode"],
            capture_output=True, text=True, timeout=5)
        current = result.stdout.strip()
        if current == target:
            print(f"[lyre] already in {target} mode")
            return
        subprocess.run(
            _nsenter + ["bash", "-c", f"echo {target} > /home/nvidia/data/param/lyre_launch_mode"],
            check=True, timeout=5)
        subprocess.run(
            _nsenter + ["systemctl", "restart", "lyre"],
            check=True, timeout=15)
        print(f"[lyre] switched from {current!r} to {target} mode, restarted")
        time.sleep(3)
    except Exception as e:
        print(f"[lyre] WARNING: could not switch to {target} mode: {e}")


_AUTO_SELF_CHECK_SCRIPT = r'''import json
import os
import shutil
import tempfile

path = "/home/ubuntu/ros2ws/install/proc_manager/share/proc_manager/param/proc_manager_ty2.0_pro.json"
desired_start_proc = ["body_control"]
desired_action = [{"power_light": "SYSTEM_SERVICE_START"}, {"robot_status": "Initing"}]

with open(path, encoding="utf-8") as stream:
    data = json.load(stream)
trigger = next((item for item in data.get("trigger", [])
               if item.get("type") == "OnNodeState"
               and item.get("topic") == "power_board_state"), None)
if trigger is None:
    raise RuntimeError("OnNodeState trigger for power_board_state was not found")
if trigger.get("start_proc") == desired_start_proc and trigger.get("action") == desired_action:
    print("already-configured")
    raise SystemExit(0)

backup = path + ".bak-auto-self-check"
if not os.path.exists(backup):
    shutil.copy2(path, backup)
trigger["start_proc"] = desired_start_proc
trigger["action"] = desired_action
directory = os.path.dirname(path)
fd, temporary = tempfile.mkstemp(prefix=os.path.basename(path) + ".tmp-", dir=directory)
try:
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        json.dump(data, stream, indent=2, ensure_ascii=False)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)
finally:
    if os.path.exists(temporary):
        os.unlink(temporary)
print("updated")
'''


def _ensure_remote_auto_self_check(cfg: dict) -> None:
    """Ensure the x86 proc_manager trigger starts body_control automatically."""
    settings = cfg.get("auto_self_check", {})
    if not settings.get("enabled", True):
        print("[auto-self-check] disabled")
        return
    host = settings.get("ssh_host", "192.168.41.1")
    user = settings.get("ssh_user", "ubuntu")
    password = settings.get("ssh_password", "")
    encoded = base64.b64encode(_AUTO_SELF_CHECK_SCRIPT.encode()).decode("ascii")
    command = f"python3 -c \"import base64; exec(base64.b64decode('{encoded}'))\""
    try:
        result = subprocess.run(
            ["sshpass", "-p", password, "ssh", "-o", "StrictHostKeyChecking=no",
             "-o", "ConnectTimeout=3", f"{user}@{host}", command],
            capture_output=True, text=True, timeout=int(settings.get("timeout", 15)))
        if result.returncode != 0:
            detail = (result.stderr or result.stdout).strip()
            raise RuntimeError(detail or f"ssh exited with status {result.returncode}")
        status = result.stdout.strip().splitlines()[-1] if result.stdout.strip() else "completed"
        print(f"[auto-self-check] {host}: {status}")
    except Exception as exc:
        print(f"[auto-self-check] WARNING: {host}: {exc}")


def _probe_remote_mics(cfg: dict) -> list[dict]:
    """Probe each configured remote mic host; see ext_devices.probe_remote_host."""
    ext_mic_cfg = cfg.get("plugins", {}).get("ext_mic", {})
    if not ext_mic_cfg.get("enabled", False):
        return []

    results = []
    for src in ext_mic_cfg.get("network_sources", []):
        ssh_host = src.get("ssh_host")
        if not ssh_host:
            continue
        results += probe_remote_host(
            ssh_host,
            src.get("ssh_user", "ubuntu"),
            src.get("ssh_password", ""),
            port=src.get("port", DEFAULT_SENDER_PORT),
            script=src.get("sender_path", DEFAULT_SENDER_PATH),
        )
    return results


from ext_devices import DEFAULT_SENDER_PATH, DEFAULT_SENDER_PORT, probe_remote_host


def _resolve_namespace(cfg: dict) -> str:
    ns = cfg.get("ros_namespace", "").strip()
    if ns:
        return re.sub(r"[^a-zA-Z0-9_]", "_", ns)
    return re.sub(r"[^a-zA-Z0-9_]", "_", socket.gethostname())


# ── Dual Domain ROS2 Init ────────────────────────────────────────────────────

class DualDomainROS2:
    """Manages two ROS2 contexts: domain 0 (tianyi) and domain 42 (agent-core).

    Both contexts share **one** FastDDS profile, because that is all FastDDS offers a
    single process — see ``_select_profile``.
    """

    @staticmethod
    def _select_profile() -> str:
        """Load the one FastDDS profile this process gets, before any participant.

        Two things were learned the hard way here, both silent when wrong.

        **FastDDS reads FASTRTPS_DEFAULT_PROFILES_FILE at participant creation, not at
        ``rclpy.init()``** — and rmw_fastrtps creates the participant lazily, with the
        first Node on the context. Code that set the variable around each
        ``rclpy.init()`` was therefore setting it around the wrong call: by the time
        the first real Node appeared, the variable held whatever had been written last,
        and both contexts got that.

        **And the profiles are cached process-wide anyway**, so switching the variable
        between contexts cannot give them different profiles. Measured on the robot: a
        process that set the vendor profile, created a domain-0 node, then set the
        loopback profile and created a domain-42 node, ended up with *both* domains
        bound to 127.0.0.1 and 192.168.41.2 — the vendor whitelist, for both. An
        earlier version of this file claimed to select a profile per context and was
        cited elsewhere as proof that per-participant profiles work. It never worked.

        What the wrong profile costs: with the loopback-only profile in force, the
        domain-0 participant bound 127.0.0.1 but not 192.168.41.2, where the vendor
        stack lives. Visible domain-0 topics fell from 77 to 33 and lyre's
        ``/audio_play/play_text`` became undiscoverable (2.76 s to discover under the
        vendor profile; still nothing after 15 s under the loopback one). Nothing was
        logged, ``/arm/status`` and ``/head/status`` survived, so the robot looked
        healthy while TTS reported success and made no sound.

        So: the vendor profile, for the whole process. Its whitelist is
        {192.168.41.2, 127.0.0.1}, which keeps the body link up and — the point of the
        fleet-wide isolation — **excludes the office LAN**, so domain 42 cannot carry
        `/remote_control/message` to another robot. It is not loopback-only: domain 42
        is also reachable from the body board on 192.168.41.x. That board runs no
        Agent Core and is internal to this robot, so nothing there can act on a
        command. Narrowing it further needs the agent-core-facing publishers moved
        into their own process, one profile each.
        """
        vendor = "/work/dds_profile.xml"
        if os.path.exists(vendor):
            os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = vendor
            print(f"[ros2] process-wide DDS profile: {vendor} "
                  f"(whitelist 192.168.41.2 + 127.0.0.1 — body link up, office LAN "
                  f"excluded on both domain 0 and domain 42)")
            return vendor
        os.environ.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)
        print(f"[ros2] WARNING {vendor} missing — no DDS profile. Both domains will "
              f"use every interface, including the office LAN: domain 42 is NOT "
              f"isolated and commands may reach other robots.")
        return ""

    def __init__(self):
        # One profile, chosen before any participant exists.
        self._dds_profile = self._select_profile()

        # Domain 0: the tianyi body controller, on 192.168.41.x.
        self.ctx_tianyi = Context()
        rclpy.init(context=self.ctx_tianyi, domain_id=0)
        self.executor_tianyi = rclpy.executors.MultiThreadedExecutor(context=self.ctx_tianyi)

        # Domain 42: Agent Core, on this same host. `/remote_control/message` carries
        # *commands* and DDS has no addressing, so every ROS_DOMAIN_ID=42 subscriber on
        # the subnet used to receive them — an instruction typed on one robot was
        # executed by a second one, same timestamp in both logs. The whitelist above is
        # what closes that: no office-LAN interface, so nothing off this robot.
        self.ctx_core = Context()
        rclpy.init(context=self.ctx_core, domain_id=42)
        self.executor_core = rclpy.executors.MultiThreadedExecutor(context=self.ctx_core)

        self._spin_threads = []

    def start_spin(self):
        """Start spinning both executors in background threads."""
        def _spin(executor, name):
            err_count = 0
            while rclpy.ok(context=executor.context):
                try:
                    executor.spin_once(timeout_sec=0.1)
                    err_count = 0
                except Exception as exc:
                    if not rclpy.ok(context=executor.context):
                        break
                    err_count += 1
                    # Transient InvalidHandle when a card tears down its ROS node
                    # during stop() must never permanently kill the domain spin thread.
                    if err_count == 1 or err_count % 100 == 0:
                        print(
                            f"[ros2] {name} spin_once error #{err_count} (continuing): {exc}",
                            flush=True,
                        )
                    time.sleep(0.02)
            print(f"[ros2] {name} spin exited", flush=True)

        t1 = threading.Thread(target=_spin, args=(self.executor_tianyi, "domain0"), daemon=True)
        t2 = threading.Thread(target=_spin, args=(self.executor_core, "domain42"), daemon=True)
        t1.start()
        t2.start()
        self._spin_threads = [t1, t2]

    def shutdown(self):
        self.executor_tianyi.shutdown()
        self.executor_core.shutdown()
        rclpy.shutdown(context=self.ctx_tianyi)
        rclpy.shutdown(context=self.ctx_core)


# ── Bundle ────────────────────────────────────────────────────────────────────

class TianyiDeviceBundle:
    def __init__(self, cfg: dict, namespace: str, ros2: DualDomainROS2, slamtec_client,
                 remote_mics: list = None):
        self._cfg = cfg
        self._plugins: list = []
        import threading as _threading
        self._hand_command_lock = _threading.RLock()
        self._arm_command_lock = _threading.RLock()
        self._arm_owner = ""
        plugins_cfg = cfg.get("plugins", {})

        if plugins_cfg.get("state", {}).get("enabled", False):
            from device import StatePlugin
            state_cfg = dict(plugins_cfg["state"])
            if cfg.get("joints_bridge", {}).get("enabled", False):
                state_cfg["publish_joints"] = False
            self._plugins.append(StatePlugin(state_cfg, namespace, ros2))
            print("[bundle] StatePlugin loaded")

        if plugins_cfg.get("camera", {}).get("enabled", False):
            from device import CameraPlugin
            self._plugins.append(CameraPlugin(plugins_cfg["camera"], namespace, ros2))
            print("[bundle] CameraPlugin loaded")

        if plugins_cfg.get("camera_snapshot", {}).get("enabled", False):
            from device import CameraSnapshotPlugin
            self._plugins.append(CameraSnapshotPlugin(
                plugins_cfg["camera_snapshot"], namespace, ros2))
            print("[bundle] CameraSnapshotPlugin loaded")

        wrist_cfg = plugins_cfg.get("wrist_camera", {})
        if wrist_cfg.get("enabled", False):
            from wrist_cameras import WristCameraPlugin
            self._plugins.append(WristCameraPlugin(wrist_cfg, namespace))
            print("[bundle] WristCameraPlugin loaded (multi-instance)")

        for config_name, class_name in (("imu", "ImuPlugin"),
                                        ("camera_depth", "DepthCameraPlugin"),
                                        ("camera_pointcloud", "PointCloudPlugin")):
            if plugins_cfg.get(config_name, {}).get("enabled", False):
                from device import ImuPlugin, DepthCameraPlugin, PointCloudPlugin
                plugin_class = {"ImuPlugin": ImuPlugin, "DepthCameraPlugin": DepthCameraPlugin,
                                "PointCloudPlugin": PointCloudPlugin}[class_name]
                self._plugins.append(plugin_class(plugins_cfg[config_name], namespace, ros2))
                print(f"[bundle] {class_name} loaded")

        if plugins_cfg.get("asr", {}).get("enabled", False):
            from device import AsrPlugin
            self._plugins.append(AsrPlugin(plugins_cfg["asr"], namespace, ros2))
            print("[bundle] AsrPlugin loaded")

        if plugins_cfg.get("nav_state", {}).get("enabled", False):
            from device import NavStatePlugin
            self._plugins.append(NavStatePlugin(plugins_cfg["nav_state"], namespace, ros2, slamtec_client))
            print("[bundle] NavStatePlugin loaded")

        if plugins_cfg.get("loco_state", {}).get("enabled", False):
            from loco_state import LocoStatePlugin
            loco_state_url = os.environ.get("SLAMTEC_URL", cfg.get("slamtec", {}).get(
                "base_url", "http://192.168.11.1:1448"))
            self._plugins.append(LocoStatePlugin(
                plugins_cfg["loco_state"], namespace, ros2, loco_state_url))
            print("[bundle] LocoStatePlugin loaded")

        if plugins_cfg.get("power_board", {}).get("enabled", False):
            from device import PowerBoardStatePlugin
            self._plugins.append(PowerBoardStatePlugin(plugins_cfg["power_board"], namespace, ros2))
            print("[bundle] PowerBoardStatePlugin loaded")

        if plugins_cfg.get("motors", {}).get("enabled", False):
            from device import MotorStatePlugin
            self._plugins.append(MotorStatePlugin(plugins_cfg["motors"], namespace, ros2))
            print("[bundle] MotorStatePlugin loaded")

        if plugins_cfg.get("hand_state", {}).get("enabled", False):
            from device import HandStatePlugin
            self._plugins.append(HandStatePlugin(plugins_cfg["hand_state"], namespace, ros2))
            print("[bundle] HandStatePlugin loaded")

        if plugins_cfg.get("remote_event", {}).get("enabled", False):
            from device import RemoteStatePlugin
            self._plugins.append(RemoteStatePlugin(plugins_cfg["remote_event"], namespace, ros2))
            print("[bundle] RemoteStatePlugin loaded")

        if plugins_cfg.get("head", {}).get("enabled", False):
            from device import HeadPlugin
            self._plugins.append(HeadPlugin(plugins_cfg["head"], namespace, ros2))
            print("[bundle] HeadPlugin loaded")

        self._head_gesture = None
        if plugins_cfg.get("head_gesture", {}).get("enabled", False):
            from device import HeadGesturePlugin
            self._head_gesture = HeadGesturePlugin(
                plugins_cfg["head_gesture"], namespace, ros2)
            self._plugins.append(self._head_gesture)
            print("[bundle] HeadGesturePlugin loaded")

        self._arm = None
        if plugins_cfg.get("arm", {}).get("enabled", False):
            from device import ArmPlugin
            self._arm = ArmPlugin(plugins_cfg["arm"], namespace, ros2)
            self._plugins.append(self._arm)
            print("[bundle] ArmPlugin loaded")

        self._arm_gesture = None
        if plugins_cfg.get("arm_gesture", {}).get("enabled", False):
            from device import ArmGesturePlugin
            self._arm_gesture = ArmGesturePlugin(
                plugins_cfg["arm_gesture"], namespace, ros2)
            self._plugins.append(self._arm_gesture)
            print("[bundle] ArmGesturePlugin loaded")

        if plugins_cfg.get("waist", {}).get("enabled", False):
            from device import WaistPlugin
            self._plugins.append(WaistPlugin(plugins_cfg["waist"], namespace, ros2))
            print("[bundle] WaistPlugin loaded")

        self._hand = None
        if plugins_cfg.get("hand", {}).get("enabled", False):
            from device import HandPlugin
            self._hand = HandPlugin(plugins_cfg["hand"], namespace, ros2)
            self._plugins.append(self._hand)
            print("[bundle] HandPlugin loaded")

        self._eef_grasp = None
        if plugins_cfg.get("eef_grasp", {}).get("enabled", False):
            from eef_grasp import TianyiEefGraspPlugin
            self._eef_grasp = TianyiEefGraspPlugin(
                plugins_cfg["eef_grasp"],
                namespace,
                ros2,
                command_executor=lambda act, cmd_args: self.dispatch("eef_grasp", {"action": act, **(cmd_args or {})}),
            )
            self._plugins.append(self._eef_grasp)
            print("[bundle] TianyiEefGraspPlugin loaded")

        self._servo = None
        if plugins_cfg.get("servo", {}).get("enabled", False):
            from servo import TianyiServoPlugin
            # Stream-shaped control of both arms and both hands (motus.control/1).
            # Present but inert: it subscribes to nothing until someone wires it
            # on the canvas and confirms.
            self._servo = TianyiServoPlugin(plugins_cfg["servo"], namespace, ros2)
            self._plugins.append(self._servo)
            print("[bundle] TianyiServoPlugin loaded")

        self._arm_servo = None
        if plugins_cfg.get("arm_servo", {}).get("enabled", False):
            from arm_servo import TianyiArmServoPlugin
            # 14-DoF arms-only streaming control card for ActuCore ik / armnavi
            # (leaves hand_l / hand_r free for eef_grasp).
            self._arm_servo = TianyiArmServoPlugin(
                plugins_cfg["arm_servo"], namespace, ros2,
                conflict=self._arm_motion_problem)
            self._plugins.append(self._arm_servo)
            print("[bundle] TianyiArmServoPlugin loaded")

        if plugins_cfg.get("tts", {}).get("enabled", False):
            from device import TtsPlugin
            self._plugins.append(TtsPlugin(plugins_cfg["tts"], namespace, ros2))
            print("[bundle] TtsPlugin loaded")

        if plugins_cfg.get("voice_play", {}).get("enabled", False):
            from device import VoicePlayActuatorPlugin
            self._plugins.append(VoicePlayActuatorPlugin(plugins_cfg["voice_play"], namespace, ros2))
            print("[bundle] VoicePlayActuatorPlugin loaded")

        if plugins_cfg.get("nav", {}).get("enabled", False):
            from device import NavPlugin
            self._plugins.append(NavPlugin(plugins_cfg["nav"], namespace, ros2, slamtec_client))
            print("[bundle] NavPlugin loaded")

        if plugins_cfg.get("home", {}).get("enabled", False):
            from device import HomePlugin
            self._plugins.append(HomePlugin(plugins_cfg["home"], namespace, ros2, slamtec_client))
            print("[bundle] HomePlugin loaded")

        if plugins_cfg.get("voice_chat", {}).get("enabled", False):
            from device import VoiceChatActuatorPlugin
            self._plugins.append(VoiceChatActuatorPlugin(plugins_cfg["voice_chat"], namespace, ros2))
            print("[bundle] VoiceChatActuatorPlugin loaded")
        if plugins_cfg.get("controlled_spatial", {}).get("enabled", False):
            from controlled_spatial import ControlledSpatialPlugin
            self._plugins.append(ControlledSpatialPlugin(plugins_cfg["controlled_spatial"], namespace, ros2, slamtec_client))
            print("[bundle] ControlledSpatialPlugin loaded")

        if plugins_cfg.get("controlled_spatial_map", {}).get("enabled", False):
            from controlled_spatial_map import ControlledSpatialMapPlugin
            self._plugins.append(ControlledSpatialMapPlugin(
                plugins_cfg["controlled_spatial_map"], namespace, ros2, slamtec_client))
            print("[bundle] ControlledSpatialMapPlugin loaded")

        if plugins_cfg.get("robot_faults", {}).get("enabled", False):
            from device import HealthCheckPlugin
            self._plugins.append(HealthCheckPlugin(plugins_cfg["robot_faults"], namespace, ros2, slamtec_client))
            print("[bundle] HealthCheckPlugin loaded (health_check)")

        if plugins_cfg.get("weigh", {}).get("enabled", False):
            # Wrist force/torque weighing card (experimental, off by default). It
            # publishes its own arm/hand commands and never calls another card.
            # It must never take the rest of the driver down with it.
            try:
                from weigh import WeighPlugin
                self._plugins.append(WeighPlugin(plugins_cfg["weigh"], namespace, ros2))
                print("[bundle] WeighPlugin loaded (weigh)")
            except Exception as e:
                print(f"[bundle] WeighPlugin NOT loaded: {e}", flush=True)

        if plugins_cfg.get("laser_scan", {}).get("enabled", False):
            from device import LaserScanPlugin
            self._plugins.append(LaserScanPlugin(plugins_cfg["laser_scan"], namespace, ros2, slamtec_client))
            print("[bundle] LaserScanPlugin loaded")

        if plugins_cfg.get("chassis_raw", {}).get("enabled", False):
            from device import ChassisRawPlugin
            self._plugins.append(ChassisRawPlugin(plugins_cfg["chassis_raw"], namespace, ros2, slamtec_client))
            print("[bundle] ChassisRawPlugin loaded")

        if plugins_cfg.get("ext_mic", {}).get("enabled", False):
            from ext_devices import ExtMicPlugin
            self._plugins.append(ExtMicPlugin(plugins_cfg["ext_mic"], namespace, ros2.executor_core,
                                              remote_devices=remote_mics or []))
            print("[bundle] ExtMicPlugin loaded")

        if plugins_cfg.get("light", {}).get("enabled", False):
            from light import LightPlugin
            self._plugins.append(LightPlugin(plugins_cfg["light"], namespace, ros2))
            print("[bundle] LightPlugin loaded")

        # An active stream reserves the base against ordinary call-shaped
        # motion. Explicit cancel/brake still goes through the stop handshake.
        # Keep this arbitration in the bundle; existing card implementations
        # and the shared navigation client remain unchanged.
        import threading as _threading
        self._base_command_lock = _threading.RLock()
        self._base_owner = ""
        self._loco_servo = None
        if plugins_cfg.get("loco_servo", {}).get("enabled", False):
            from loco_servo_process import LocoServoPlugin
            self._loco_servo = LocoServoPlugin(
                plugins_cfg["loco_servo"], namespace, ros2,
                conflict=self._base_motion_problem)
            self._plugins.append(self._loco_servo)
            print("[bundle] LocoServoPlugin loaded")

        self._head_command_lock = _threading.RLock()
        self._head_servo = None
        if plugins_cfg.get("head_servo", {}).get("enabled", False):
            from head_servo_process import HeadServoPlugin
            self._head_servo = HeadServoPlugin(
                plugins_cfg["head_servo"], namespace, ros2,
                conflict=self._head_motion_problem)
            if self._head_gesture is not None:
                self._head_gesture.set_head_owner(self._head_servo.reserves_head)
            self._plugins.append(self._head_servo)
            print("[bundle] HeadServoPlugin loaded")

        self._head_motions_for = self._plugins
        self._head_motions = self._build_head_motions()

    def _build_head_motions(self) -> dict[str, set[str]]:
        # Derived from the plugins' own HEAD_MOTION_ACTIONS so a new head-moving
        # action cannot silently bypass head_servo arbitration.
        return {
            tool["name"]: set(plugin.HEAD_MOTION_ACTIONS)
            for plugin in self._plugins
            if getattr(plugin, "HEAD_MOTION_ACTIONS", None)
            for tool in (plugin.get_tools() if hasattr(plugin, "get_tools")
                         else [plugin.get_tool()])
        }

    # 核心插件始终自动启动，其余等 MCP action:start 触发（懒启动）
    _ALWAYS_START = {
        'StatePlugin', 'AsrPlugin', 'RemoteStatePlugin', 'TtsPlugin',
        'ExtMicPlugin', 'CameraSnapshotPlugin', 'ControlledSpatialPlugin',
        'LocoStatePlugin',
        'WristCameraPlugin',
    }

    def start_all(self) -> None:
        self._started_plugins: set = set()
        started = 0
        lazy = 0
        for i, p in enumerate(self._plugins):
            name = type(p).__name__
            if name in self._ALWAYS_START:
                try:
                    p.start()
                    self._started_plugins.add(p)
                    started += 1
                except Exception as e:
                    print(f"[bundle] {name} start() FAILED: {e}", flush=True)
                    import traceback
                    traceback.print_exc()
            else:
                lazy += 1
        print(f"[bundle] {started} plugins auto-started, {lazy} lazy (total {started+lazy})", flush=True)

    def stop_all(self) -> None:
        for p in self._plugins:
            try:
                p.stop()
            except Exception:
                pass
        print("[bundle] All plugins stopped")

    def get_all_tools(self) -> list:
        tools = []
        for p in self._plugins:
            if hasattr(p, 'get_tools'):
                tools.extend(p.get_tools())
            else:
                tools.append(p.get_tool())
        return tools

    def dispatch(self, tool_name: str, args: dict) -> dict | None:
        servo = self._loco_servo
        motions = {"nav": {"move_to", "move_by", "rotate", "rotate_to"},
                   "home": {"go_home"}, "chassis_raw": {"move", "rotate"}}
        stops = {"nav": "cancel", "home": "cancel", "chassis_raw": "brake"}
        action = args.get("action", "start")
        base_action = action in motions.get(tool_name, set()) or action == stops.get(tool_name)
        if base_action:
            base_action = any(
                tool["name"] == tool_name
                for plugin in self._plugins
                for tool in (plugin.get_tools() if hasattr(plugin, "get_tools")
                             else [plugin.get_tool()]))
        if servo is not None and (tool_name == "loco_servo" or base_action):
            with self._base_command_lock:
                if base_action:
                    if action in motions.get(tool_name, set()) and servo.reserves_chassis():
                        return {"state": "error", "owner": "loco_servo", "error":
                                "loco_servo reserves the chassis for velocity navigation; "
                                f"pause/stop loco_servo before {tool_name}.{action}"}
                    released = servo.pause_for_explicit_command(f"{tool_name}.{action}")
                    if released is False:
                        return {"state": "error", "error":
                                "loco_servo SDK stop unconfirmed; retry after firmware heartbeat expiry"}
                    if action in motions.get(tool_name, set()):
                        # Retain ownership even after an ambiguous timeout.
                        # Cancel/brake explicitly releases it, never an inferred
                        # completion or an old plugin's private poll flag.
                        self._base_owner = tool_name
                result = self._dispatch(tool_name, args)
                if base_action and action == stops.get(tool_name):
                    api = result.get("api_result", {}) if isinstance(result, dict) else {}
                    if (isinstance(result, dict) and not result.get("error")
                            and result.get("state") != "error"
                            and isinstance(api, dict) and not api.get("error")):
                        self._base_owner = ""
                return result
        head_servo = getattr(self, "_head_servo", None)
        if getattr(self, "_head_motions_for", None) is not self._plugins:
            self._head_motions = self._build_head_motions()
            self._head_motions_for = self._plugins
        head_motion_action = action in self._head_motions.get(tool_name, set())
        if head_servo is not None and (
                (tool_name == "head_servo" and action != "info")
                or head_motion_action):
            with self._head_command_lock:
                if head_motion_action and head_servo.reserves_head():
                    return {
                        "state": "error",
                        "owner": "head_servo",
                        "error": (
                            "head_servo reserves the head for velocity following; "
                            f"pause/stop head_servo before {tool_name}.{action}"
                        ),
                    }
                return self._dispatch(tool_name, args)
        arm_servo = getattr(self, "_arm_servo", None)
        eef_grasp = getattr(self, "_eef_grasp", None)
        hand = getattr(self, "_hand", None)
        # Fail-closed action classification: every verb on `arm` / `arm_gesture` except
        # read-only/lifecycle/stop actions is treated as a motion command so newly added
        # verbs can never silently bypass `arm_servo` or `eef_grasp` mutual exclusion.
        arm_non_motion = {"info", "start", "stop", "cancel"}
        arm_releases = {
            "arm": {"stop"},
            "arm_gesture": {"cancel"},
        }
        arm_motion_action = tool_name in ("arm", "arm_gesture") and bool(action) and action not in arm_non_motion
        arm_release_action = action in arm_releases.get(tool_name, set())
        # Acquire `_hand_command_lock` for `servo.start`/`resume` whenever either `_eef_grasp`
        # or `_hand` exists so 26-DoF servo activation is serialized with concurrent `hand.*`
        # commands (which also hold `_hand_command_lock` while checking `_servo_active()`).
        needs_hand_guard = (
            (tool_name == "servo" and action in ("start", "resume") and (eef_grasp is not None or hand is not None))
            or (eef_grasp is not None and tool_name == "arm_gesture" and arm_motion_action)
        )
        needs_arm_guard = arm_servo is not None and (
            (tool_name == "arm_servo" and action != "info")
            or (tool_name == "servo" and action in ("start", "resume"))
            or arm_motion_action
            or arm_release_action
        )
        if needs_hand_guard or needs_arm_guard:
            # Lock order: `_hand_command_lock` (if needed) -> `_arm_command_lock` (if needed),
            # preventing check-then-act races between `eef_grasp.grasp`/`hand.*` and `servo.start`/`arm_gesture`.
            from contextlib import nullcontext
            hand_ctx = self._hand_command_lock if needs_hand_guard else nullcontext()
            arm_ctx = self._arm_command_lock if needs_arm_guard else nullcontext()
            with hand_ctx:
                if needs_hand_guard and eef_grasp is not None:
                    if tool_name == "servo":
                        side = "both"
                    elif tool_name == "arm_gesture" and action == "salute":
                        side = str(args.get("salute_side") or args.get("side") or "both")
                    else:
                        side = str(args.get("side") or "both")
                    hand_problem = self._hand_motion_problem(side)
                    if hand_problem:
                        return {
                            "state": "error",
                            "owner": "eef_grasp",
                            "error": f"{hand_problem} (blocked {tool_name}.{action})",
                        }
                with arm_ctx:
                    if needs_arm_guard:
                        if tool_name == "servo" and arm_servo.reserves_arms():
                            return {
                                "state": "error",
                                "owner": "arm_servo",
                                "error": (
                                    "arm_servo reserves both arms for continuous IK control; "
                                    f"pause/stop arm_servo before servo.{action}"
                                ),
                            }
                        if arm_motion_action and arm_servo.reserves_arms():
                            return {
                                "state": "error",
                                "owner": "arm_servo",
                                "error": (
                                    "arm_servo reserves both arms for continuous IK control; "
                                    f"pause/stop arm_servo before {tool_name}.{action}"
                                ),
                            }
                    result = self._dispatch(tool_name, args)
                    if needs_arm_guard:
                        ok = isinstance(result, dict) and not result.get("error") and result.get("state") != "error"
                        code = result.get("code") if isinstance(result, dict) else None
                        if tool_name == "arm" and action == "move_ctrl" and (
                            ok or code in ("arm_no_motion", "arm_feedback_timeout")
                        ):
                            self._arm_owner = "arm.move_ctrl"
                        elif tool_name == "arm" and action == "move_pos" and ok:
                            # Only returning motors to position control (`arm.move_pos`) clears a prior force_position latch.
                            if self._arm_owner == "arm.move_ctrl":
                                self._arm_owner = ""
                    return result
        if tool_name == "eef_grasp" and action == "stop" and eef_grasp is not None:
            if hasattr(eef_grasp, "request_interrupt"):
                eef_grasp.request_interrupt()
            return self._dispatch(tool_name, args)
        if tool_name in ("hand", "eef_grasp") and action not in ("info", "start", "stop"):
            # Preempt any in-flight blocking grasp wait BEFORE acquiring `_hand_command_lock`
            # so `eef_grasp.release` (or a hand command) never stalls ~2.8 s behind a sleep.
            if eef_grasp is not None and (
                (tool_name == "eef_grasp" and action == "release") or tool_name == "hand"
            ):
                if hasattr(eef_grasp, "request_interrupt"):
                    eef_grasp.request_interrupt()
            with self._hand_command_lock:
                # 26-DoF `servo` continuously writes `/inspire_hand/ctrl/*` at ~30 Hz, so
                # even `eef_grasp.release` would be overwritten on the next tick. Require
                # pausing/stopping `servo` before any hand motion (including release).
                blocks_on_servo = (
                    tool_name == "hand"
                    or (tool_name == "eef_grasp" and action in ("prepare_grasp", "grasp", "hold", "release"))
                )
                if blocks_on_servo and self._servo_active():
                    return {
                        "state": "error",
                        "owner": "servo",
                        "error": (
                            "servo (26-DoF) reserves arms and hands; "
                            f"pause/stop servo before {tool_name}.{action}"
                        ),
                    }
                if tool_name == "hand":
                    side = str(args.get("side") or "both")
                    problem = self._hand_motion_problem(side)
                    if problem:
                        return {
                            "state": "error",
                            "owner": "eef_grasp",
                            "error": f"{problem} (blocked {tool_name}.{action})",
                        }
                return self._dispatch(tool_name, args)
        return self._dispatch(tool_name, args)

    def _head_motion_problem(self) -> str:
        gesture = self._head_gesture
        if gesture is not None and gesture.is_active():
            return (
                "head_gesture sequence is active; call head_gesture.cancel "
                "before starting/resuming head_servo"
            )
        return ""

    def _servo_active(self) -> bool:
        servo = getattr(self, "_servo", None)
        if servo is None:
            return False
        try:
            return bool(servo.reserves_arms_and_hands())
        except Exception:
            # Fail closed if servo reservation query raises unexpectedly.
            return True

    def _hand_motion_problem(self, side: str = "both") -> str:
        # Blocks conflicting `hand.*`, `arm_gesture.*`, and 26-DoF `servo` while holding;
        # `arm.move_pos`/`move_traj`/`move_ctrl` are intentionally allowed so the arm can
        # lift or carry a held object without opening the fingers.
        if self._eef_grasp is not None and self._eef_grasp.is_holding(side):
            held = self._eef_grasp.held_sides()
            if not held:
                return ""
            uncertain = (
                self._eef_grasp.holding_uncertain_sides()
                if hasattr(self._eef_grasp, "holding_uncertain_sides")
                else []
            )
            if uncertain and set(uncertain) >= set(held):
                release_arg = "both" if len(held) > 1 else held[0]
                return (
                    f"eef_grasp has no confirmed hand feedback on {held} (conservatively assumed held); "
                    f"call eef_grasp.release(side={release_arg!r}) to open and clear the latch before "
                    "running conflicting hand/arm-gesture/servo actions"
                )
            return (
                f"eef_grasp is currently holding an object on {held}; "
                "call eef_grasp.release before running conflicting hand/arm-gesture/servo actions"
            )
        return ""

    def _arm_motion_problem(self) -> str:
        if self._servo_active():
            return (
                "servo (26-DoF) is actively streaming; pause/stop servo "
                "before starting/resuming arm_servo"
            )
        if self._arm_gesture is not None and self._arm_gesture.is_active():
            return (
                "arm_gesture sequence is active; call arm_gesture.cancel "
                "before starting/resuming arm_servo"
            )
        if self._arm is not None and self._arm.is_active():
            return (
                "arm.move_traj sequence is active; wait for it to finish or call "
                "arm.move_pos before starting/resuming arm_servo"
            )
        if self._arm_owner:
            return (
                f"{self._arm_owner} owns the arms (arm.stop does not exit force-position/velocity mode); "
                "call arm.move_pos before starting/resuming arm_servo"
            )
        return ""

    def _base_motion_problem(self) -> str:
        if self._base_owner:
            return (f"{self._base_owner} owns the chassis; use nav.cancel, "
                    "home.cancel or chassis_raw.brake before starting/resuming loco_servo")
        return ""

    def _dispatch(self, tool_name: str, args: dict) -> dict | None:
        for p in self._plugins:
            plugin_tools = p.get_tools() if hasattr(p, 'get_tools') else [p.get_tool()]
            for tool_def in plugin_tools:
                if tool_def["name"] == tool_name:
                    if tool_def["type"] == "resource":
                        return p.dispatch(tool_name, args)
                    default_action = tool_def.get("default_action", "start")
                    action = args.pop("action", default_action)
                    # 懒启动：首次 start 时真正初始化插件。
                    # 注意这条路径每个插件只走一次（进了 _started_plugins 就再也
                    # 不出来），所以一个能被 stop 的插件，它的 dispatch("start")
                    # 必须自己有能力重新 arm——不能指望这里。否则 stop 之后就是
                    # 永久失效，而 info 还报着一个健康的状态。
                    if action == "start" and p not in self._started_plugins:
                        try:
                            p.start()
                            self._started_plugins.add(p)
                            print(f"[bundle] {type(p).__name__} lazy-started via MCP")
                        except Exception as e:
                            return {"state": "error", "error": f"start failed: {e}"}
                    args['_tool_name'] = tool_name
                    result = p.dispatch(action, args)
                    # 工具存在但插件不认这个 action：别把 None 冒泡上去，
                    # 否则 HTTP 层会报成 "Unknown tool"，把排查引向错误方向。
                    if result is None:
                        return {"state": "error",
                                "error": f"Unknown action: {action} (tool={tool_name})"}
                    # A plugin that only knows its own verbs declines these
                    # rather than failing at them — see common/lifecycle.py.
                    if action in _lifecycle.LIFECYCLE_ACTIONS and _lifecycle.is_declined(result):
                        return _lifecycle.reply(action, p in self._started_plugins)
                    return result
        return None


# ── MCP HTTP server ───────────────────────────────────────────────────────────

_bundle: TianyiDeviceBundle | None = None
_domain_bridge_proc: subprocess.Popen | None = None


def _start_domain_bridge(cfg: dict) -> None:
    """Start socket bridge to forward domain 42 topics to agent-core.

    The bridge runs as a separate process with dds-local.xml, receiving messages
    from plugins via Unix sockets and publishing them to agent-core on domain 42.

    This allows plugins to continue publishing "normally" while the actual cross-domain
    communication is handled transparently by the bridge.
    """
    global _domain_bridge_proc
    if not cfg.get("domain_bridge", {}).get("enabled", False):
        # Fallback: check old joints_bridge config for backward compatibility
        if not cfg.get("joints_bridge", {}).get("enabled", False):
            return
        print("[bundle] WARNING: joints_bridge config is deprecated, use domain_bridge instead", flush=True)

    bridge_path = Path(__file__).parent / "socket_bridge.py"
    bridge_env = os.environ.copy()

    # Socket bridge must use the same DDS config as agent-core (loopback only)
    # to ensure they can communicate on domain 42
    bridge_env["FASTRTPS_DEFAULT_PROFILES_FILE"] = "/opt/phanthy-motus/dds-local.xml"
    bridge_env["ROS_DOMAIN_ID"] = "42"

    try:
        _domain_bridge_proc = subprocess.Popen(
            [sys.executable, str(bridge_path)],
            env=bridge_env,
        )
        print(f"[bundle] socket bridge started (pid={_domain_bridge_proc.pid})", flush=True)
        print("[bundle] domain 42 publishers will route through bridge to agent-core", flush=True)
        
        # Wait a moment for sockets to be created
        time.sleep(2)
    except Exception as e:
        print(f"[bundle] socket bridge FAILED: {e}", flush=True)



def make_handler():
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            msg = fmt % args
            if '"POST /mcp' in msg and '200' in msg:
                return
            # Escape and cap: msg embeds the raw request line, which on host
            # networking is remote-controlled bytes going straight into the
            # Docker log framer (log injection / control-byte corruption).
            safe = msg.encode("unicode_escape").decode("ascii")[:200]
            print(f"[mcp] {self.address_string()} {safe}")

        def _send(self, status: int, body: str):
            encoded = body.encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(encoded)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, Accept")
            self.end_headers()
            self.wfile.write(encoded)

        def do_GET(self):
            # `/mcp/sse` is what the client actually asks for. agent-core builds
            # the URL as `<mcp url>/sse`, and the configured url already ends in
            # `/mcp` — so this driver's `/sse` has never once been reached, and
            # every probe since the SSE subscription shipped has 404'd. Four of
            # the fifteen drivers here serve `/mcp/sse`; that is the convention.
            #
            # `/sse` stays accepted: dropping it would be betting that nothing
            # else ever learned to call it, and the bet buys nothing.
            if self.path.split("?")[0] in ("/mcp/sse", "/sse"):
                # SSE streaming endpoint for ACP completion events
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()

                client_queue = _queue.Queue(maxsize=64)
                with _sse_lock:
                    _sse_clients.append(client_queue)
                try:
                    while True:
                        try:
                            data = client_queue.get(timeout=30)
                            self.wfile.write(f"data: {data}\n\n".encode())
                            self.wfile.flush()
                        except _queue.Empty:
                            self.wfile.write(b": ping\n\n")
                            self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    with _sse_lock:
                        if client_queue in _sse_clients:
                            _sse_clients.remove(client_queue)
                return
            self.send_response(404)
            self.end_headers()

        def do_OPTIONS(self):
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, Accept")
            self.end_headers()

        def do_POST(self):
            # Receive a file into this container: `POST /file/upload`, the way a
            # `format: file` tool argument reaches a service that shares no
            # filesystem with agent-core. See common/file_intake.py.
            #
            # Two ordering requirements, both silent when violated: this must
            # precede `self.rfile.read(...)`, which would consume the body the
            # upload needs, and any `self.path not in ("/mcp", ...)` check, which
            # would 404 the upload before it is recognised.
            #
            # Imported here rather than at module level on purpose: several tests
            # lift this handler out of main.py by AST and exec only the selected
            # definitions, so a module global would be undefined there -- a
            # NameError on every POST, including ordinary JSON-RPC.
            try:
                from common import file_intake as _file_intake
            except ImportError:  # a checkout without common/ on the path
                _file_intake = None
            if _file_intake is not None and _file_intake.serve_upload(self):
                return
            length = int(self.headers.get("Content-Length", 0))
            raw = self.rfile.read(length)
            try:
                rpc = json.loads(raw)
            except Exception:
                self._send(400, json.dumps({"jsonrpc": "2.0", "id": None,
                                             "error": {"code": -32700, "message": "Parse error"}}))
                return

            rid    = rpc.get("id")
            method = rpc.get("method", "")
            params = rpc.get("params") or {}

            if rid is None:
                self.send_response(202)
                self.end_headers()
                return

            def ok(result):
                self._send(200, json.dumps({"jsonrpc": "2.0", "id": rid, "result": result}))

            def err(code, msg):
                self._send(200, json.dumps({"jsonrpc": "2.0", "id": rid,
                                             "error": {"code": code, "message": msg}}))

            try:
                if method == "initialize":
                    ok({
                        "protocolVersion": "2024-11-05",
                        "capabilities": {"tools": {}},
                        "serverInfo": {"name": _bundle._cfg.get("name", "tianyi2-device-bundle"), "version": "1.0.0"},
                    })
                elif method == "tools/list":
                    ok({"tools": _bundle.get_all_tools()})
                elif method == "tools/call":
                    name   = params.get("name", "")
                    args   = params.get("arguments") or {}
                    result = _bundle.dispatch(name, args)
                    if result is None:
                        err(-32601, f"Unknown tool: {name}")
                    else:
                        tool_result = {
                            "content": [{
                                "type": "text",
                                "text": json.dumps(result, ensure_ascii=False),
                            }],
                        }
                        if (isinstance(result, dict)
                                and (result.get("state") == "error"
                                     or result.get("error"))):
                            tool_result["isError"] = True
                        ok(tool_result)
                else:
                    err(-32601, f"Method not found: {method}")
            except Exception as e:
                import traceback
                traceback.print_exc()
                err(-32603, str(e))

    return Handler


# ── Entry point ───────────────────────────────────────────────────────────────


def _start_registration(mcp_port: int, name: str, category: str):
    """Register this driver with agent-core in a background thread, then heartbeat every 30s."""
    import urllib.request as _urllib
    import ssl as _ssl
    agent_core_url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
    payload = json.dumps({
        "name": name,
        "url":  f"http://localhost:{mcp_port}/mcp",
        "category": category,
    }).encode()
    _ctx = _ssl.create_default_context()
    _ctx.check_hostname = False
    _ctx.verify_mode = _ssl.CERT_NONE

    def _run():
        import time as _t
        while True:
            try:
                req = _urllib.Request(
                    f"{agent_core_url}/api/mcp", data=payload,
                    headers={"Content-Type": "application/json"}, method="POST",
                )
                with _urllib.urlopen(req, timeout=3, context=_ctx):
                    pass
                _t.sleep(30)
            except Exception as e:
                print(f"[register] failed: {e}, retrying in 5s")
                _t.sleep(5)
    threading.Thread(target=_run, daemon=True, name="register").start()


def main():
    global _bundle

    cfg       = _load_config()
    namespace = _resolve_namespace(cfg)
    mcp_port  = int(cfg.get("mcp_port", 15707))

    print(f"[bundle] namespace={namespace} mcp_port={mcp_port}")

    # Repair the x86 proc_manager trigger before ROS plugins start publishing.
    _ensure_remote_auto_self_check(cfg)

    # Slamtec HTTP client
    slamtec_url = os.environ.get("SLAMTEC_URL", cfg.get("slamtec", {}).get("base_url", "http://192.168.11.1:1448"))
    from nav_client import SlamtecClient
    slamtec_client = SlamtecClient(slamtec_url)
    print(f"[bundle] Slamtec client → {slamtec_url}")

    # Ensure host lyre service is in audio mode (ASR + TTS, no built-in dialogue)
    _ensure_lyre_audio_mode()

    # Ensure TCP audio sender is running on host for network mics (also probes remote devices)
    remote_mics = _probe_remote_mics(cfg)

    # Dual-domain ROS2
    ros2 = DualDomainROS2()
    ros2.start_spin()
    print("[bundle] ROS2 initialized: domain 0 (body controller) + domain 42 (local bridge)")
    print("[bundle] Note: domain 42 uses same DDS profile as domain 0 (192.168.41.2 + 127.0.0.1)")
    print("[bundle] External agent-core communication handled by domain_bridge process")

    # Enable transparent bridge routing for domain 42 publishers
    if cfg.get("domain_bridge", {}).get("enabled", False):
        import bridge_integration
        bridge_integration.enable(ros2.ctx_core)

    _bundle = TianyiDeviceBundle(cfg, namespace, ros2, slamtec_client, remote_mics=remote_mics)
    _bundle.start_all()
    _start_domain_bridge(cfg)

    _start_registration(mcp_port, cfg.get("name", "X-humanoid Tianyi 2.0 Pro Bundle"), "driver")

    server = ThreadingHTTPServer(("", mcp_port), make_handler())
    print(f"[bundle] MCP server → http://localhost:{mcp_port}")

    def _shutdown(signum, frame):
        print(f"[bundle] signal {signum}, shutting down")
        if _domain_bridge_proc is not None:
            _domain_bridge_proc.terminate()
        _bundle.stop_all()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _shutdown)
    signal.signal(signal.SIGINT, _shutdown)

    try:
        server.serve_forever()
    finally:
        if _domain_bridge_proc is not None and _domain_bridge_proc.poll() is None:
            _domain_bridge_proc.terminate()
        _bundle.stop_all()
        ros2.shutdown()


if __name__ == "__main__":
    main()

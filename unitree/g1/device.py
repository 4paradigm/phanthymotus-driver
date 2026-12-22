#!/usr/bin/env python3
"""
drivers/unitree/g1/device.py — Unitree G1 设备插件（重构版）。

设计原则：
  - 一个设备 = 一个 tool，tool schema 含 type 字段（sensor / actuator）
  - sensor：只读声明，驱动启动时自动 start，数据通过 ROS2 topic 输出
  - actuator：单 tool + action 参数分发操作
  - start/stop 不暴露给 LLM，由驱动生命周期管理

插件：
  MicPlugin          (sensor)    — UDP multicast → ROS2 topic
  NativeTtsPlugin    (actuator)  — G1 内置 TTS + 音量控制
  LedPlugin          (actuator)  — LED 灯带控制
  LocoStatePlugin    (sensor)    — DDS SportModeState → ROS2 topic
  LocoPlugin         (actuator)  — 运动控制
  ArmActionPlugin    (actuator)  — 手臂动作
  StatePlugin        (sensor)    — DDS LowState → IMU/battery ROS2 topic
  VisionCapturePlugin (actuator) — 复用 camera_rgb 保存照片/视频
"""

from datetime import datetime
import json
import math
import os
from pathlib import Path
import queue
import select
import shutil
import socket
import ssl
import struct
import subprocess
import tempfile
import threading
import time
import urllib.request
from uuid import uuid4

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import Header, String
from audio_msgs.msg import AudioChunk

from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
from pointcloud_utils import gravity_align_inplace
import sport_mode_state as _SMS

# ── 常量 ──────────────────────────────────────────────────────────────────────

MIC_GROUP_IP = "239.168.123.161"
MIC_PORT     = 5555
MIC_RATE     = 16000          # Hz
CHUNK_BYTES  = 1024           # bytes per ROS2 publish (~32ms at 16kHz/16bit/mono)

_LOW_LAT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=200,
    durability=DurabilityPolicy.VOLATILE,
)


# ── 工具函数 ──────────────────────────────────────────────────────────────────

def _get_local_ip() -> str:
    """返回本机在 192.168.123.x 网段的 IP；失败则用 UDP trick 兜底。"""
    try:
        import netifaces
        for iface in netifaces.interfaces():
            addrs = netifaces.ifaddresses(iface).get(netifaces.AF_INET, [])
            for addr in addrs:
                if addr["addr"].startswith("192.168.123."):
                    return addr["addr"]
    except ImportError:
        pass
    try:
        # Was `socket.AF_DGRAM`, which does not exist — the AttributeError was
        # swallowed by the `except Exception` below, so this whole fallback was
        # dead and always returned "". An empty local_ip makes the multicast join
        # fall back to INADDR_ANY, letting the routing table pick the interface;
        # on a robot with both the internal 192.168.123.x link and an office LAN
        # that is a coin toss, and it fails silently either way.
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("192.168.123.1", 1))
        ip = s.getsockname()[0]
        s.close()
        # Only accept an address actually on the robot's own link. The routing
        # table will happily answer with the office-LAN address when there is no
        # 192.168.123.x route, and binding the multicast join to that interface
        # means never receiving the mic stream at all — a confident wrong answer.
        #
        # Returning "" falls back to INADDR_ANY and lets the kernel choose, which
        # is what this function did for its entire life while the typo made this
        # branch unreachable. Keeping that behaviour for the non-robot case means
        # fixing the typo cannot make anything worse than it already was.
        return ip if ip.startswith("192.168.123.") else ""
    except Exception:
        return ""


def _pcm_has_variation(pcm: bytes) -> bool:
    """Return whether a PCM-16LE chunk contains more than one sample value."""
    sample_count = len(pcm) // 2
    if sample_count < 2:
        return False
    samples = struct.unpack_from(f"<{sample_count}h", pcm)
    return min(samples) != max(samples)


# ── MicPlugin (sensor) ───────────────────────────────────────────────────────

class _MicNode(Node):
    def __init__(self, topic: str):
        super().__init__("g1_mic")
        self._topic  = topic
        self._pub    = self.create_publisher(AudioChunk, topic, _LOW_LAT_QOS)
        self._sock:   socket.socket | None = None
        self._thread: threading.Thread | None = None
        # The pump's own stop signal, separate from `_sock`.
        #
        # `_pump` used to loop on `while self._sock is not None` and re-read that
        # attribute every iteration. A stop immediately followed by a start — the
        # canvas does config→start→stop→config→start within seconds — could catch
        # the old thread inside its publish loop; by the time it re-read
        # `self._sock` it saw the *new* socket and carried on. Two pump threads
        # then read the same socket, each assembling 1024-byte chunks from its own
        # interleaved half of the packets, and every further stop/start could add
        # another. The published audio is spliced from several misaligned streams,
        # which is exactly what "ASR text repeats and drops syllables" looks like.
        #
        # An Event belongs to one capture session, so a thread signalled to stop
        # stays stopped no matter what happens to `_sock` afterwards.
        self._stop_evt = threading.Event()
        self.state   = "idle"
        self._packet_count = 0
        self._varying_chunk_count = 0
        self._last_packet_ts = 0.0
        self.get_logger().info(f"MicNode ready — topic: {topic}")

    def start_capture(self) -> str:
        if self._sock is not None:
            return self._topic
        local_ip = _get_local_ip()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("", MIC_PORT))
        mreq = struct.pack(
            "4s4s",
            socket.inet_aton(MIC_GROUP_IP),
            socket.inet_aton(local_ip) if local_ip else b"\x00\x00\x00\x00",
        )
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        sock.settimeout(0.5)
        self._sock   = sock
        self._packet_count = 0
        self._varying_chunk_count = 0
        stop_evt = threading.Event()
        self._stop_evt = stop_evt
        # The Event is passed in rather than read off `self`, so this thread can
        # only ever be stopped by the session that created it.
        self._thread = threading.Thread(
            target=self._pump, args=(sock, stop_evt), daemon=True)
        self._thread.start()
        self.get_logger().info(f"Capture started — multicast {MIC_GROUP_IP}:{MIC_PORT}")
        return self._topic

    def stop_capture(self) -> None:
        self._stop_evt.set()
        if self._sock:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None
        # Wait for the pump to actually be gone before returning. Without this a
        # start() arriving straight after could run alongside the previous pump,
        # and two pumps splitting one packet stream is what garbles the audio.
        # Bounded by the socket's 0.5s timeout; the join budget is well past it.
        thread, self._thread = self._thread, None
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)
            if thread.is_alive():
                self.get_logger().warning(
                    "[mic] capture thread did not exit within 2s — "
                    "it is signalled to stop and holds a closed socket")
        self.state = "idle"
        self.get_logger().info("Capture stopped")

    def _pump(self, sock: socket.socket, stop_evt: threading.Event) -> None:
        buf = bytearray()
        while not stop_evt.is_set():
            try:
                data, _ = sock.recvfrom(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            self._packet_count += 1
            self._last_packet_ts = time.monotonic()
            buf.extend(data)
            while len(buf) >= CHUNK_BYTES and not stop_evt.is_set():
                chunk = bytes(buf[:CHUNK_BYTES])
                buf   = buf[CHUNK_BYTES:]
                if _pcm_has_variation(chunk):
                    self._varying_chunk_count += 1
                try:
                    msg = AudioChunk()
                    msg.header = Header()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.format = "audio/pcm-16k"
                    msg.data   = list(chunk)
                    self._pub.publish(msg)
                except Exception as e:
                    self.get_logger().error(f"[mic] publish error: {e}")
                    break


class MicPlugin:
    PREFIX = "mic"

    def __init__(self, plugin_config: dict, namespace: str, executor, audio_client=None):
        self._topic = f"/{namespace}/mic/audio"
        self._node  = _MicNode(self._topic)
        executor.add_node(self._node)

    def get_tool(self) -> dict:
        return {
            "name": "mic",
            "type": "sensor",
            "multiInstance": False,
            "description": f"G1 microphone — captures UDP multicast audio (PCM-16 16kHz mono) and publishes to ROS2 topic {self._topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._topic, "format": "audio/pcm-16k"}],
        }

    def start(self) -> None:
        self._node.start_capture()  # start capture early but no self-check here

    def stop(self) -> None:
        self._node.stop_capture()

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            # Start capture if not already running
            self._node.start_capture()
            # Self-check: verify full pipeline (multicast → ROS2 publish → subscribable)
            state, message = self._self_check()
            return {"state": state, "message": message} if message else {"state": state}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            last_ago = int((time.monotonic() - self._node._last_packet_ts) * 1000) if self._node._last_packet_ts > 0 else -1
            return {
                "state": self._node.state,
                "topic_out": [{"topic": self._topic, "format": "audio/pcm-16k"}],
                "packets": self._node._packet_count,
                "last_packet_ago_ms": last_ago,
            }
        return None

    def _rival_publishers(self) -> int:
        """How many *other* nodes are publishing our audio topic.

        Two publishers on one audio topic is silently catastrophic and has no
        other symptom. Each captures the same multicast independently and cuts it
        into 1024-byte chunks on its own buffer boundary, so a subscriber
        receives two interleaved, misaligned copies — which ASR renders as
        repeated and dropped syllables, pointing the investigation at the speech
        stack rather than at the wiring.

        It is easy to end up here: a second driver container left running
        alongside the one compose manages. `ros_namespace` defaults to the
        hostname, and both containers share the host's network namespace, so both
        resolve to the identical topic name.

        Counted rather than prevented — this node cannot stop another process —
        but an `error` state with a reason beats inferring it from garbled text.

        **Counted by number, not by name.** The first version of this excluded
        our own publisher with `node_name != self._node.get_name()`, which is
        wrong in precisely the case it was written for: the rival is a second
        copy of this same driver, so its node is *also* called `g1_mic` and the
        filter removed it too — the guard could never fire. Node names are not
        unique in ROS 2; only GIDs are. We publish exactly one endpoint on this
        topic, so anything beyond the first is somebody else, whatever it calls
        itself.

        `max(0, ...)` because our own publisher may not have reached the graph
        yet. Under-counting there is the safe direction: a missed warning costs
        an investigation, a false one costs a robot that refuses to start.
        """
        try:
            infos = self._node.get_publishers_info_by_topic(self._topic)
        except Exception:
            return 0            # older rclpy, or the graph is not up yet
        return max(0, len(infos) - 1)

    def _self_check(self) -> tuple[str, str]:
        """Verify mic pipeline: multicast receiving + ROS2 topic subscribable.

        Check 0: nobody else is publishing this topic.
        Check 1: multicast packets arriving (in-process).
        Check 1b: PCM actually varies (voice wake-up mode off → flat PCM).
        Check 2: ROS2 topic receivable from a subprocess (avoids same-process
                 FastDDS intra-participant matching issues).
        """
        import time as _t

        rivals = self._rival_publishers()
        if rivals:
            # Confirm before refusing. The DDS graph does not drop an endpoint
            # the instant its process dies, so right after someone stops the
            # duplicate container the discovery data still lists it — and
            # refusing then would turn the *fix* into what looks like a new
            # fault. A second look a moment later costs one second on a path
            # that already waits up to three for multicast.
            _t.sleep(1.0)
            rivals = self._rival_publishers()
        if rivals:
            self._node.state = "error"
            return "error", (
                f"{self._topic} 上还有另外 {rivals} 个发布者 —— 音频会被两路交错"
                f"切分破坏，ASR 表现为文字重复、漏字。通常是同一台机器上多跑了一份"
                f"驱动容器（compose 只管 embodied-unitree-g1），请停掉多余的那个。")

        # Check 1: multicast receiving
        if self._node._packet_count == 0:
            deadline = _t.monotonic() + 3.0
            while _t.monotonic() < deadline and self._node._packet_count == 0:
                _t.sleep(0.1)
        if self._node._packet_count == 0:
            self._node.state = "error"
            return "error", "no multicast packets received in 3s"

        # Check 1b: PCM variation. The robot can keep sending flat PCM while
        # voice wake-up mode is off — packets arrive, but the samples never
        # move, and downstream ASR would just hear silence forever. Require a
        # new chunk with actual sample variation before start succeeds.
        varying_before = self._node._varying_chunk_count
        deadline = _t.monotonic() + 3.0
        while (
            _t.monotonic() < deadline
            and self._node._varying_chunk_count == varying_before
        ):
            _t.sleep(0.1)

        if self._node._varying_chunk_count == varying_before:
            self._node.state = "error"
            return "error", (
                "麦克风启动失败：收到音频数据，但没有检测到声音波动。"
                "请使用机器人遥控器同时按下 L1+L2，将语音状态切换为唤醒模式，"
                "然后重新开启智能控制。")

        # Check 2: ROS2 topic receivable — use subprocess to avoid same-process DDS issues
        check_script = (
            "import sys, rclpy, time;"
            "from rclpy.node import Node;"
            "from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy;"
            "from audio_msgs.msg import AudioChunk;"
            "rclpy.init();"
            "n = Node('_mic_check');"
            "qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,"
            "history=HistoryPolicy.KEEP_LAST, depth=10, durability=DurabilityPolicy.VOLATILE);"
            "ok = [False];"
            "n.create_subscription(AudioChunk, sys.argv[1], lambda m: ok.__setitem__(0, True), qos);"
            "dl = time.monotonic() + 3.0;"
            "\nwhile time.monotonic() < dl and not ok[0]: rclpy.spin_once(n, timeout_sec=0.1)\n"
            "rclpy.shutdown();"
            "sys.exit(0 if ok[0] else 1)"
        )
        try:
            result = subprocess.run(
                ["python3", "-c", check_script, self._topic],
                timeout=5,
                capture_output=True,
            )
            if result.returncode != 0:
                self._node.state = "error"
                return "error", "topic published but not receivable via ROS2"
        except (subprocess.TimeoutExpired, Exception) as e:
            self._node.state = "error"
            return "error", f"ROS2 subscribe check failed: {e}"

        self._node.state = "running"
        return "running", ""


# ── NativeTtsPlugin (actuator) ───────────────────────────────────────────────

class NativeTtsPlugin:
    PREFIX = "tts"

    def __init__(self, plugin_config: dict, namespace: str, executor, audio_client: AudioClient):
        self._client = audio_client

    def get_tool(self) -> dict:
        return {
            "name": "tts",
            "type": "actuator",
            "multiInstance": False,
            "description": "G1 on-board TTS engine — synthesize text to robot speech, control volume",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["speak", "get_volume", "set_volume"],
                        "description": "Action to perform",
                    },
                    "text":   {"type": "string",  "description": "Text to speak"},
                    "voice":  {"type": "integer", "description": "Voice ID (default 0)"},
                    "volume": {"type": "integer", "description": "Volume 0-100"},
                },
                "required": ["action"],
                "x-resource": "mouth",
                "x-action-params": {
                    "speak":      {"params": ["text", "voice"],  "description": "Synthesize text to speech on the robot"},
                    "get_volume": {"params": [],                 "description": "Get current speaker volume"},
                    "set_volume": {"params": ["volume"],         "description": "Set speaker volume (0-100)"},
                },
                "x-hooks": {
                    "on_notify": {"action": "speak"},
                },
            },
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "speak":
            text  = args.get("text", "")
            voice = int(args.get("voice", 0))
            ret   = self._client.TtsMaker(text, voice)
            return {"ret": ret, "text": text}
        elif action == "get_volume":
            ret = self._client.GetVolume()
            return {"ret": ret}
        elif action == "set_volume":
            vol = int(args.get("volume", 50))
            ret = self._client.SetVolume(vol)
            return {"ret": ret, "volume": vol}
        return None


# ── SpeakerPlugin (actuator) ─────────────────────────────────────────────────

APP_NAME = "g1_speaker"


class _SpeakerNode(Node):
    # Prefill is counted in bytes, not chunks: the upstream chunk size is the
    # TTS's choice (perception sends 3200B/100ms, README.md allows down to
    # 1024B), so "3 chunks ≈ 300ms" silently became 96ms on a conforming
    # producer — starting the drain already starved of the 300ms block it is
    # about to try to assemble.
    PREFILL_BYTES = 9600  # ~300ms @ 16k/16bit/mono before playback starts
    MERGE_BYTES = 9600  # merge into ~300ms blocks before calling PlayStream
    EMPTY_POLL_S = 0.1  # _buf.get timeout — one unit of "idle"
    # Idle tolerance. Only EXIT_AFTER_IDLE moved: it used to be 3 (300ms), so a
    # stall of one text chunk's synthesis on the TTS side tore the drain thread
    # down, and restarting it cost another PREFILL_BYTES on top of the stall.
    # That is why a gap upstream was always audibly *longer* on the robot than
    # the stall that caused it. FLUSH_AFTER_IDLE stays short on purpose: when
    # the stream goes quiet mid-utterance the MCU holds at most MAX_LEAD_S, so
    # pushing the partial block out early is what shortens the silence.
    FLUSH_AFTER_IDLE = 2  # 200ms with no data → push out the partial block
    EXIT_AFTER_IDLE = 15  # 1.5s with nothing at all → drain thread may exit
    # How far ahead of the audio timeline PlayStream may run. The old code did
    # `duration - elapsed - 0.08` per block with no cumulative deadline, so it
    # ran 220ms of wall clock per 300ms of audio — a permanent, compounding
    # +80ms/block overrun of the MCU's queue.
    MAX_LEAD_S = 0.24

    # Sentinel meaning "utterance finished, flush what you have now".
    _END_OF_UTTERANCE = object()

    def __init__(self, audio_client: AudioClient):
        super().__init__("g1_speaker")
        self._client = audio_client
        self._topic: str | None = None
        self._sub    = None
        self._idx    = 0
        self.state   = "idle"
        self._buf = queue.Queue()
        self._pending_bytes = 0  # bytes buffered while no drain thread is running
        self._draining = threading.Event()
        self._drain_thread: threading.Thread | None = None
        self._last_chunk_time = 0.0
        self._flush_timer = None
        # 打断/暂停控制
        self._lock = threading.Lock()
        self._interrupt_flag = threading.Event()
        self._pause_event = threading.Event()
        self._pause_event.set()  # 初始为非暂停状态
        self._muted = False  # interrupt 后静默，丢弃后续 chunks 直到新 utterance
        # Clear stale PlayStream session from previous container run (MCU keeps state across reboot)
        self._client.PlayStop(APP_NAME)
        self.get_logger().info("SpeakerNode ready")

    def start_play(self, topic: str) -> str:
        if self._sub is not None:
            if self._topic == topic:
                self.get_logger().info(f"[speaker] already subscribing {topic}, skip")
                return self._topic
            # topic changed — stop old subscription first
            self.get_logger().info(f"[speaker] topic changed {self._topic} → {topic}, re-subscribing")
            self.stop_play()
        self._topic = topic
        self._muted = False  # 新 start 时清除静默
        self.get_logger().info(f"[speaker] creating subscription: topic={topic}, msg_type=AudioChunk, qos=LOW_LAT")
        self._sub = self.create_subscription(
            AudioChunk, topic, self._on_chunk, _LOW_LAT_QOS,
        )
        self.state = "ready"
        self.get_logger().info(f"[speaker] subscription created, waiting for chunks on {topic}")
        return topic

    def stop_play(self) -> None:
        if self._flush_timer is not None:
            self._flush_timer.cancel()
            self.destroy_timer(self._flush_timer)
            self._flush_timer = None
        if self._sub is not None:
            self.destroy_subscription(self._sub)
            self._sub = None
        self._draining.clear()
        self._pause_event.set()  # 确保 drain thread 不会卡在 pause wait
        self._interrupt_flag.set()  # 确保 drain thread 退出
        if self._drain_thread is not None:
            self._drain_thread.join(timeout=2)
            self._drain_thread = None
        self._interrupt_flag.clear()
        # flush remaining buffer
        while not self._buf.empty():
            try:
                self._buf.get_nowait()
            except queue.Empty:
                break
        self._pending_bytes = 0
        try:
            self._client.PlayStop(APP_NAME)
        except Exception as e:
            self.get_logger().warn(f"PlayStop error: {e}")
        self.state = "idle"
        self.get_logger().info("Speaker stopped")

    def interrupt(self) -> dict:
        """立即中止播放：清空 buffer，停止 SDK，保持 subscription。"""
        with self._lock:
            self._interrupt_flag.set()
            # 清空 buffer
            while not self._buf.empty():
                try:
                    self._buf.get_nowait()
                except queue.Empty:
                    break
            self._pending_bytes = 0
            # 停止 SDK 播放
            try:
                self._client.PlayStop(APP_NAME)
            except Exception as e:
                self.get_logger().warn(f"[speaker] interrupt PlayStop error: {e}")
            # 等 drain thread 退出
            if self._drain_thread is not None and self._drain_thread.is_alive():
                self._drain_thread.join(timeout=1)
                self._drain_thread = None
            self._interrupt_flag.clear()
            self._pause_event.set()
            self._draining.clear()
            self._muted = True  # 静默：丢弃后续 TTS chunks 直到新 utterance
            self.state = "ready"
        self.get_logger().info("[speaker] interrupted — buffer cleared, muted until new utterance")
        return {"state": "ready", "action": "interrupted"}

    def pause(self) -> dict:
        """暂停播放：停止 SDK，保留 buffer 中未播放的内容。"""
        with self._lock:
            if self.state not in ("playing", "ready"):
                return {"state": self.state, "error": "not playing"}
            self._pause_event.clear()  # drain thread 将阻塞在 wait()
            try:
                self._client.PlayStop(APP_NAME)
            except Exception as e:
                self.get_logger().warn(f"[speaker] pause PlayStop error: {e}")
            self.state = "paused"
        self.get_logger().info(f"[speaker] paused — buffer size={self._buf.qsize()}")
        return {"state": "paused", "buffer_chunks": self._buf.qsize()}

    def resume(self) -> dict:
        """恢复播放：从 buffer 中剩余内容继续。"""
        with self._lock:
            if self.state != "paused":
                return {"state": self.state, "error": "not paused"}
            self.state = "playing"
            self._pause_event.set()  # 唤醒 drain thread
            # 如果 drain thread 已经退出了（pause 时退出），重新启动
            if self._drain_thread is None or not self._drain_thread.is_alive():
                if not self._buf.empty():
                    self._start_drain()
        self.get_logger().info("[speaker] resumed")
        return {"state": "playing"}

    # EOF magic: 8 bytes (4 samples [1,-1,1,-1])，标记 utterance 结束
    AUDIO_EOF_MAGIC = b'\x01\x00\xff\xff\x01\x00\xff\xff'

    def _on_chunk(self, msg: AudioChunk) -> None:
        pcm = bytes(msg.data)
        now = time.monotonic()
        self._idx += 1

        # 检测 EOF magic：utterance 结束标记
        if len(pcm) == 8 and pcm == self.AUDIO_EOF_MAGIC:
            if self._muted:
                self._muted = False
                self.get_logger().info("[speaker] unmuted — received EOF marker")
                return
            # EOF 是明确的「本句结束」信号。用它立刻冲出残块，就不必靠空等超时
            # 来发现句尾 —— 否则放宽 FLUSH_AFTER_IDLE 会给每句尾都加上几百 ms。
            self._last_chunk_time = now
            if self._draining.is_set():
                self._buf.put(self._END_OF_UTTERANCE)
            elif not self._buf.empty() and self.state == "playing":
                self._start_drain()
            return  # EOF 不入 buffer、不播放

        # Muted 状态：interrupt 后丢弃来自旧 utterance 的 chunks
        if self._muted:
            self._last_chunk_time = now
            return  # 丢弃，等 EOF 到达

        self._buf.put(pcm)
        # 只统计「等待 drain 启动」期间攒下的字节。drain 运行时这些 chunk 是被
        # 消耗掉的，计入就会让计数器一路涨到整句大小 —— 等 drain 因
        # EXIT_AFTER_IDLE 自行退出后，下一句的第一个 chunk 就满足了 prefill。
        # 旧代码读 _buf.qsize() 时天然没有这个问题，因为那是个派生量。
        if not self._draining.is_set():
            self._pending_bytes += len(pcm)
        self._last_chunk_time = now
        # 更新状态：收到 chunk 时如果是 ready，变为 playing
        if self.state == "ready":
            self.state = "playing"
        if (not self._draining.is_set() and self.state == "playing"
                and self._pending_bytes >= self.PREFILL_BYTES):
            self._start_drain()
        elif not self._draining.is_set() and self.state == "playing" and self._flush_timer is None:
            # start a flush timer — if no more chunks arrive, drain what we have
            self._flush_timer = self.create_timer(0.2, self._check_flush)

    def _start_drain(self) -> None:
        if self._flush_timer is not None:
            self._flush_timer.cancel()
            self.destroy_timer(self._flush_timer)
            self._flush_timer = None
        self._pending_bytes = 0
        self._draining.set()
        self._drain_thread = threading.Thread(target=self._drain, daemon=True)
        self._drain_thread.start()

    def _check_flush(self) -> None:
        """Timer callback: if no new chunks for 300ms and buffer non-empty, start drain."""
        if self._flush_timer is not None:
            self._flush_timer.cancel()
            self.destroy_timer(self._flush_timer)
            self._flush_timer = None
        if not self._draining.is_set() and not self._buf.empty() and self.state == "playing":
            idle = time.monotonic() - self._last_chunk_time
            if idle >= 0.15:
                self._start_drain()

    def _drain(self) -> None:
        play_idx = 0
        merged = b''
        idle = 0
        max_idle = 0
        deadline = None
        while self._draining.is_set():
            # 检查 interrupt
            if self._interrupt_flag.is_set():
                return
            # 检查 pause（阻塞等待 resume 或 interrupt）
            if not self._pause_event.wait(timeout=0.1):
                continue  # 还在 paused，循环检查 interrupt

            try:
                item = self._buf.get(timeout=self.EMPTY_POLL_S)
                idle = 0
            except queue.Empty:
                idle += 1
                max_idle = max(max_idle, idle)
                if merged and idle >= self.FLUSH_AFTER_IDLE:
                    play_idx += 1
                    deadline = self._play_merged(merged, play_idx, deadline)
                    merged = b''
                elif not merged and idle >= self.EXIT_AFTER_IDLE:
                    break
                continue
            if item is self._END_OF_UTTERANCE:
                # 句尾：立刻把残块播完，但不退出线程 —— 下一句马上就来，
                # 重建线程要重新攒满 PREFILL_BYTES，那就是可听的空洞。
                if merged:
                    play_idx += 1
                    deadline = self._play_merged(merged, play_idx, deadline)
                    merged = b''
                continue
            merged += item
            if len(merged) >= self.MERGE_BYTES:
                play_idx += 1
                deadline = self._play_merged(merged, play_idx, deadline)
                merged = b''
        if merged and not self._interrupt_flag.is_set():
            play_idx += 1
            self._play_merged(merged, play_idx, deadline)
        self._draining.clear()
        # 清掉 drain 运行期间可能漏进来的计数（_on_chunk 的检查与这里存在竞态），
        # 保证下一句必须重新攒满 PREFILL_BYTES 才启动。
        self._pending_bytes = 0
        # 播放完毕，回到 ready（如果没有被 interrupt/stop）
        if self.state == "playing":
            self.state = "ready"
        self.get_logger().info(
            f"[speaker] drain finished: blocks={play_idx} "
            f"max_idle={max_idle * self.EMPTY_POLL_S:.1f}s"
        )

    def _play_merged(self, pcm: bytes, idx: int, deadline: float | None) -> float | None:
        """Send one block; return the wall-clock deadline for the next one."""
        # 播放前再次检查 interrupt
        if self._interrupt_flag.is_set():
            return deadline
        duration = len(pcm) / 32000
        t0 = time.monotonic()
        try:
            code, data = self._client.PlayStream(APP_NAME, "0", pcm)
            if code != 0:
                self.get_logger().error(f"[speaker] PlayStream error code={code}, data={data}")
        except Exception as e:
            self.get_logger().error(f"[speaker] PlayStream error: {e}")
        now = time.monotonic()
        # Cumulative deadline rather than a per-block `- 0.08`: the old form had
        # no way to give back the lead it took, so it drifted 80ms further ahead
        # of the MCU on every block. Here the lead is bounded by MAX_LEAD_S no
        # matter how long the utterance runs.
        if deadline is None:
            deadline = t0
        deadline += duration
        if deadline < now:
            # PlayStream itself is the bottleneck — stop accruing a debt we
            # cannot pay off and re-anchor on the current time.
            deadline = now
        wake = deadline - self.MAX_LEAD_S
        if wake > now and not self._interrupt_flag.is_set():
            time.sleep(wake - now)
        return deadline


class SpeakerPlugin:
    PREFIX = "speaker"

    def __init__(self, plugin_config: dict, namespace: str, executor, audio_client: AudioClient):
        self._node = _SpeakerNode(audio_client)
        executor.add_node(self._node)

    def get_tool(self) -> dict:
        return {
            "name": "speaker",
            "type": "actuator",
            "multiInstance": False,
            "description": "G1 speaker — subscribes to ROS2 topic and streams PCM-16k audio to robot speaker",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "info"],
                        "description": "Action to perform",
                    },
                    "input_topic": {
                        "type": "string",
                        "description": "ROS2 topic to subscribe for PCM audio (provided by canvas connection)",
                    },
                },
                "required": ["action"],
            },
            "topic_in": [{"format": "audio/pcm-16k"}],
        }

    def start(self) -> None:
        pass  # startup sound is played on first dispatch(start) when project starts

    def _play_startup_sound(self) -> None:
        """Play startup PCM by directly calling PlayStream in small blocks with pacing."""
        import pathlib
        pcm_path = pathlib.Path(__file__).parent / 'resource' / 'startup_beep.pcm'
        try:
            pcm = pcm_path.read_bytes()
            block_size = 9600  # ~300ms per block
            deadline = None
            for offset in range(0, len(pcm), block_size):
                block = pcm[offset:offset + block_size]
                t0 = time.monotonic()
                code, _ = self._node._client.PlayStream(APP_NAME, "0", block)
                if code != 0:
                    self._node.get_logger().warn(f"[speaker] startup sound stopped at offset {offset}: code={code}")
                    return
                # Same bounded cumulative deadline as _SpeakerNode._play_merged.
                # This loop did not even subtract the PlayStream call's own cost,
                # so it ran further ahead of the MCU than the streaming path.
                now = time.monotonic()
                deadline = (t0 if deadline is None else deadline) + len(block) / 32000
                if deadline < now:
                    deadline = now
                wake = deadline - _SpeakerNode.MAX_LEAD_S
                if wake > now:
                    time.sleep(wake - now)
            self._node.get_logger().info(f"[speaker] startup sound OK ({len(pcm)} bytes)")
        except Exception as e:
            self._node.get_logger().warn(f"[speaker] startup sound error: {e}")

    def stop(self) -> None:
        self._node.stop_play()

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action != "info":
            self._node.get_logger().info(f"[speaker] dispatch action={action}, args={args}")
        if action in ("start", "play"):
            topic = args.get("input_topic", "")
            if not topic:
                return {"error": "Missing input_topic"}
            # Always stop first to ensure clean restart
            self._node.stop_play()
            # Play startup sound synchronously before starting subscription
            self._play_startup_sound()
            topic = self._node.start_play(topic)
            return {"state": "ready", "topic": topic}
        elif action == "stop":
            self._node.stop_play()
            return {"state": "idle"}
        elif action == "info":
            return {
                "state": self._node.state,
                "topic": self._node._topic,
                "buffer_chunks": self._node._buf.qsize(),
            }
        return None


# ── Speaker Isolated Process Mode ─────────────────────────────────────────────

class _SpeakerCommands:
    """Speaker subprocess command handling, separate from ROS/SDK for tests.

    `start` plays an 8 s beep before subscribing. It used to run inline on the
    single command loop, so a `stop` sent meanwhile queued behind it for up to
    8 s -- past Core's 5 s per-card stop deadline, which then dropped the
    connection (BrokenPipe in the driver) and reported the stop unconfirmed.
    Now `start` runs on its own thread and replies when it finishes; `stop`
    cancels it within one beep block and replies at once. A `start` for the
    topic already subscribed is a no-op: no beep, no re-subscription.
    """

    def __init__(self, node, play_beep, reply):
        self._node, self._play_beep, self._reply = node, play_beep, reply
        self._lock = threading.Lock()      # serialises node subscribe/stop
        self._starter = None               # (thread, cancel event, topic)

    def cancel_start(self):
        starter, self._starter = self._starter, None
        if starter:
            starter[1].set()
            starter[0].join(timeout=2)

    def _start(self, request_id, topic):
        cancel = threading.Event()

        def run():
            with self._lock:
                if cancel.is_set():
                    return self._reply(request_id, {"state": "idle", "cancelled": True})
                self._node.stop_play()
            self._play_beep(cancel)
            with self._lock:
                if cancel.is_set():
                    return self._reply(request_id, {"state": "idle", "cancelled": True})
                topic_now = self._node.start_play(topic)
            self._reply(request_id, {"state": "ready", "topic": topic_now})

        thread = threading.Thread(target=run, daemon=True, name="speaker_start")
        self._starter = (thread, cancel, topic)
        thread.start()

    def handle(self, request_id, action, args):
        try:
            if action in ("start", "play"):
                topic = args.get("input_topic", "")
                if not topic:
                    return self._reply(request_id, {"error": "Missing input_topic"})
                starter = self._starter
                if starter and starter[0].is_alive() and starter[2] == topic:
                    # Same start already in flight: answer when it lands.
                    def follow():
                        starter[0].join()
                        with self._lock:
                            state = self._node.state
                        self._reply(request_id, {"state": "ready" if state != "idle" else "idle",
                                                 "topic": topic})
                    return threading.Thread(target=follow, daemon=True).start()
                with self._lock:
                    already = self._node._sub is not None and self._node._topic == topic
                if already:
                    return self._reply(request_id, {"state": "ready", "topic": topic})
                self.cancel_start()
                return self._start(request_id, topic)
            if action == "stop":
                self.cancel_start()
                with self._lock:
                    self._node.stop_play()
                return self._reply(request_id, {"state": "idle"})
            if action == "info":
                with self._lock:
                    return self._reply(request_id, {
                        "state": self._node.state, "topic": self._node._topic,
                        "buffer_chunks": self._node._buf.qsize()})
            if action in ("interrupt", "pause", "resume"):
                return self._reply(request_id, getattr(self._node, action)())
            self._reply(request_id, None)
        except Exception as e:
            self._reply(request_id, {"error": str(e)})


def _speaker_process(network_iface: str, namespace: str, plugin_config: dict,
                     command_queue, result_queue):
    """Subprocess: runs SpeakerNode with its own DDS context + ROS2.

    Owns an independent AudioClient whose PlayStream RPC is not blocked by
    the main process's lidar/SLAM DDS traffic.
    """
    # Spawned child: fresh interpreter, does not inherit the parent's sys.stdout.
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except ImportError:
        pass

    import os as _os
    import sys as _sys
    _os.setsid()

    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        ChannelFactoryInitialize(0, network_iface)

        # NOTE: a fd-1 -> /dev/null shuffle used to live here. Removed: it made this
        # subprocess a second unsynchronised writer on the parent's log pipe, which
        # is how torn records were produced. SDK prints are gated at source now.

        audio_client = AudioClient()
        audio_client.SetTimeout(10.0)
        audio_client.Init()

        import rclpy as _rclpy
        from rclpy.executors import MultiThreadedExecutor
        _rclpy.init()
        executor = MultiThreadedExecutor()

        node = _SpeakerNode(audio_client)
        executor.add_node(node)

        import threading
        spin_thread = threading.Thread(
            target=lambda: _spin_until_shutdown(executor),
            daemon=True, name="speaker_spin",
        )
        spin_thread.start()

        result_queue.put({"ready": True})
        print(f"[Speaker:subprocess] ready, pid={_os.getpid()}", flush=True)
    except Exception as e:
        result_queue.put({"ready": False, "error": str(e)})
        return

    def _play_beep(cancel):
        """Play the startup beep; stop at the next block once `cancel` is set."""
        import pathlib
        pcm_path = pathlib.Path(__file__).parent / 'resource' / 'startup_beep.pcm'
        try:
            pcm = pcm_path.read_bytes()
            block_size = 9600
            deadline = None
            for off in range(0, len(pcm), block_size):
                if cancel.is_set():
                    print(f"[Speaker:subprocess] startup sound cancelled at offset {off}", flush=True)
                    return
                block = pcm[off:off + block_size]
                t0 = time.monotonic()
                code, _ = audio_client.PlayStream(APP_NAME, "0", block)
                if code != 0:
                    print(f"[Speaker:subprocess] startup sound stopped at offset {off}: code={code}", flush=True)
                    return
                # Bounded cumulative deadline, as in _SpeakerNode._play_merged.
                now = time.monotonic()
                deadline = (t0 if deadline is None else deadline) + len(block) / 32000
                if deadline < now:
                    deadline = now
                wake = deadline - _SpeakerNode.MAX_LEAD_S
                if wake > now:
                    cancel.wait(wake - now)
            print(f"[Speaker:subprocess] startup sound OK ({len(pcm)} bytes)", flush=True)
        except Exception as e:
            print(f"[Speaker:subprocess] startup sound error: {e}", flush=True)

    commands = _SpeakerCommands(node, _play_beep,
                                lambda request_id, result: result_queue.put({"id": request_id, "result": result}))

    # Command loop
    while True:
        try:
            cmd = command_queue.get()
        except Exception:
            break
        if cmd is None:
            break
        commands.handle(cmd.get("id"), cmd.get("action", ""), cmd.get("args", {}))

    commands.cancel_start()
    node.stop_play()
    executor.shutdown()


def _spin_until_shutdown(executor):
    import rclpy as _rclpy
    while _rclpy.ok():
        executor.spin_once(timeout_sec=0.1)


class SpeakerIsolatedProxy:
    """Main-process proxy: forwards speaker commands to isolated subprocess."""

    PREFIX = "speaker"

    def __init__(self, plugin_config: dict, namespace: str, executor, audio_client=None,
                 network_iface: str = "eth0"):
        import multiprocessing as _mp
        import queue as _q

        self._ipc_lock = threading.Lock()
        self._request_id = 0
        self._waiters = {}  # request id -> (event, [result])
        self._startup_error = None

        ctx = _mp.get_context("spawn")
        self._command_queue = ctx.Queue()
        self._result_queue = ctx.Queue()
        self._proc = ctx.Process(
            target=_speaker_process,
            args=(network_iface, namespace, plugin_config,
                  self._command_queue, self._result_queue),
            daemon=False,
            name="speaker_isolated",
        )
        self._proc.start()
        import atexit
        atexit.register(self.stop)
        try:
            result = self._result_queue.get(timeout=20.0)
        except _q.Empty:
            self._startup_error = "speaker subprocess startup timed out"
            print(f"[Speaker:proxy] {self._startup_error}", flush=True)
            return
        if not result.get("ready"):
            self._startup_error = result.get("error", "subprocess failed to start")
            print(f"[Speaker:proxy] {self._startup_error}", flush=True)
            return
        print(f"[Speaker:proxy] subprocess ready, pid={self._proc.pid}", flush=True)
        threading.Thread(target=self._route_results, daemon=True, name="speaker_results").start()

    def _route_results(self):
        # Replies come back in completion order, not request order: a `stop`
        # answers while an earlier `start` is still playing its beep.
        while self._proc.is_alive() or not self._result_queue.empty():
            try:
                result = self._result_queue.get(timeout=1.0)
            except Exception:
                continue
            with self._ipc_lock:
                waiter = self._waiters.pop(result.get("id"), None)
            if waiter:
                waiter[1].append(result.get("result"))
                waiter[0].set()

    def get_tool(self) -> dict:
        return {
            "name": "speaker",
            "type": "actuator",
            "multiInstance": False,
            "description": "G1 speaker — subscribes to ROS2 topic and streams PCM-16k audio to robot speaker",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "info"],
                        "description": "Action to perform",
                    },
                    "input_topic": {
                        "type": "string",
                        "description": "ROS2 topic to subscribe for PCM audio (provided by canvas connection)",
                    },
                },
                "required": ["action"],
            },
            "topic_in": [{"format": "audio/pcm-16k"}],
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        if self._proc and self._proc.is_alive():
            self._command_queue.put(None)
            self._proc.join(timeout=5)
            if self._proc.is_alive():
                self._proc.terminate()

    def dispatch(self, action: str, args: dict) -> dict | None:
        if not self._proc or not self._proc.is_alive():
            return {"error": self._startup_error or "speaker subprocess is not running"}
        # The lock covers only registration and the send, never the wait, so
        # `stop` is not queued behind a `start` that is still playing its beep.
        done, box = threading.Event(), []
        with self._ipc_lock:
            self._request_id += 1
            request_id = self._request_id
            self._waiters[request_id] = (done, box)
            self._command_queue.put({"id": request_id, "action": action, "args": dict(args)})
        if done.wait(15.0):
            return box[0]
        with self._ipc_lock:
            self._waiters.pop(request_id, None)
        return {"error": f"speaker action '{action}' timed out (15s)"}

class SmartMotionPlugin:
    """统一打断/暂停控制卡片。协调 speaker + loco 的中止和暂停。"""
    PREFIX = "smart_motion"

    def __init__(self, plugin_config: dict, namespace: str, executor,
                 speaker_plugin=None, loco_plugin=None):
        self._speaker = speaker_plugin
        self._loco = loco_plugin

    def get_tool(self) -> dict:
        return {
            "name": "smart_motion",
            "type": "actuator",
            "multiInstance": False,
            "description": "SmartMotion — 运动控制，提供运动打断能力",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["interrupt_motion", "status"],
                        "description": "Action to perform",
                    },
                },
                "required": ["action"],
                "x-action-params": {
                    "interrupt_motion": {"params": [], "description": "停止机器人当前运动"},
                    "status":           {"params": [], "description": "查询当前运动状态"},
                },
                "x-hooks": {
                    "on_interrupt_motion": {"action": "interrupt_motion"},
                },
            },
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "interrupt_motion":
            return self._do_interrupt_motion()
        elif action == "status":
            return {
                "motion": self._loco.dispatch("info", {}) if self._loco else None,
            }
        return None

    def _do_interrupt_motion(self) -> dict | None:
        if self._loco:
            return self._loco.dispatch("stop_move", {})
        return {"error": "no loco plugin"}


# ── LedPlugin (actuator) ─────────────────────────────────────────────────────

from led_control import LedPlugin  # Re-export for existing bundle imports.


# ── Per-frame / per-message error log throttling ─────────────────────────────

class _ErrorLogThrottle:
    """Log transition into error unthrottled (1st failure), then sample every `every` failures."""

    def __init__(self, every: int = 100):
        self._every = max(1, int(every))
        self._count = 0

    def record_error(self) -> tuple[bool, int]:
        self._count += 1
        return (self._count == 1 or self._count % self._every == 0), self._count

    def record_success(self) -> int:
        prev = self._count
        self._count = 0
        return prev


# ── LocoStatePlugin (sensor) ─────────────────────────────────────────────────

def _extract_body_twist(velocity, yaw_speed, yaw_rad=None, rotate_world: bool = False) -> list:
    """Convert raw rt/odommodestate linear velocity & yaw_speed into motus.odom/1 6-axis twist.

    Empirically verified on Unitree G1 (497.4 Hz rt/odommodestate, +86.4 deg yaw + 1.27 m walk):
    `velocity[0:2]` is already in body frame (BODY RMSE 0.033 m/s vs WORLD RMSE 0.277 m/s) and
    `yaw_speed` matches `d(imu.rpy[2])/dt` within 0.004 rad/s (86.3 deg vs 86.4 deg).
    Unmeasured axes (vz, wx, wy) stay None (never 0.0) per motus.odom/1 Rule #1.
    If `rotate_world` is True and `yaw_rad` is finite, rotates (vx, vy) from world
    frame into body frame via R(-yaw).
    """
    vx = float(velocity[0]) if velocity is not None and len(velocity) > 0 else None
    vy = float(velocity[1]) if velocity is not None and len(velocity) > 1 else None
    wz = float(yaw_speed) if yaw_speed is not None else None
    if vx is not None and not math.isfinite(vx):
        vx = None
    if vy is not None and not math.isfinite(vy):
        vy = None
    if wz is not None and not math.isfinite(wz):
        wz = None
    if rotate_world and vx is not None and vy is not None:
        if yaw_rad is not None and math.isfinite(float(yaw_rad)):
            c, s = math.cos(float(yaw_rad)), math.sin(float(yaw_rad))
            vx, vy = c * vx + s * vy, -s * vx + c * vy
        else:
            vx = vy = None
    return [vx, vy, None, None, None, wz]


class _LocoStateNode(Node):
    """Subscribes to DDS odommodestate + sportmodestate and republishes as JSON to ROS2.

    The two topics carry *different* IDL types on G1: rt/odommodestate uses the
    unitree_go SportModeState_ layout (odometry/IMU), while rt/sportmodestate uses
    the much smaller unitree_hg SportModeState_ (fsm_id/fsm_mode/task_id/task_time).
    Subscribing to the latter with the go type silently never matches.

    Publishes a standard `motus.odom/1` (`state/odom`) stream alongside the legacy
    vendor-shaped `/loco/state` JSON so Navi gets averaged 10 Hz body-frame twist
    from the 500 Hz DDS feed without breaking existing consumers.
    """

    _ODOM_INTERVAL = 0.1  # 10 Hz throttle

    def __init__(self, odom_topic: str, motion_topic: str,
                 motus_odom_topic: str = "", rotate_world_velocity: bool = False):
        super().__init__("g1_loco_state")
        self._odom_pub   = self.create_publisher(String, odom_topic,   _LOW_LAT_QOS)
        self._motion_pub = self.create_publisher(String, motion_topic, _LOW_LAT_QOS)
        self._motus_odom_pub = (
            self.create_publisher(String, motus_odom_topic, _LOW_LAT_QOS)
            if motus_odom_topic else None
        )
        self._rotate_world_velocity = bool(rotate_world_velocity)
        self._last_state: dict = {}
        self._last_fsm: dict = {}
        self._lock       = threading.Lock()
        self._last_odom_time: float = 0.0
        self._burst: list = []
        self._burst_size: int = 0
        self._samples: int = 0
        self._stamp_ms: int = 0
        self._stamp_provenance: dict = {}

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
            odom_sub = ChannelSubscriber("rt/odommodestate", SportModeState_)
            odom_sub.Init(self._on_odom, 10)
            self.get_logger().info(f"LocoStateNode subscribed rt/odommodestate → {odom_topic}")
        except Exception as e:
            self.get_logger().warn(f"LocoStateNode: failed to subscribe rt/odommodestate: {e}")

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from sport_mode_state import SportModeState_ as HgSportModeState_
            sport_sub = ChannelSubscriber("rt/sportmodestate", HgSportModeState_)
            sport_sub.Init(self._on_motion, 10)
            self.get_logger().info(f"LocoStateNode subscribed rt/sportmodestate → {motion_topic}")
        except Exception as e:
            self.get_logger().warn(f"LocoStateNode: failed to subscribe rt/sportmodestate: {e}")

    def _format_state(self, msg) -> dict:
        imu = msg.imu_state
        return {
            "mode":          msg.mode,
            "gait_type":     msg.gait_type,
            "body_height":   msg.body_height,
            "position":      list(msg.position),
            "velocity":      list(msg.velocity),
            "yaw_speed":     msg.yaw_speed,
            "foot_force":    list(msg.foot_force),
            "imu": {
                "quaternion":    list(imu.quaternion),
                "gyroscope":     list(imu.gyroscope),
                "accelerometer": list(imu.accelerometer),
                "rpy":           list(imu.rpy),
            },
        }

    def _accumulate_odom(self, msg) -> None:
        if self._motus_odom_pub is None:
            return
        try:
            from common.odom import resolve_stamp_ms
            imu = getattr(msg, "imu_state", None)
            rpy = getattr(imu, "rpy", None) if imu is not None else None
            yaw_rad = float(rpy[2]) if rpy is not None and len(rpy) >= 3 else None
            row = _extract_body_twist(
                getattr(msg, "velocity", None),
                getattr(msg, "yaw_speed", None),
                yaw_rad=yaw_rad,
                rotate_world=self._rotate_world_velocity,
            )
            stamp_ms, provenance = resolve_stamp_ms(
                vendor_ms=None,
                received_ms=int(time.time() * 1000),
            )
        except Exception as exc:
            throttle = getattr(self, "_odom_read_err", None)
            if throttle is None:
                throttle = self._odom_read_err = _ErrorLogThrottle(every=100)
            should_log, n = throttle.record_error()
            if should_log:
                self.get_logger().warn(f"motus.odom/1 read failed (n={n}): {exc}")
            return
        throttle = getattr(self, "_odom_read_err", None)
        if throttle is not None:
            throttle.record_success()
        self._burst.append(row)
        self._stamp_ms = stamp_ms
        self._stamp_provenance = provenance

    def _publish_motus_odom(self, state: dict) -> None:
        if self._motus_odom_pub is None:
            return
        try:
            from common.odom import build_sample, mean_twist
            burst, self._burst = self._burst, []
            self._burst_size = len(burst)
            sample = build_sample(
                stamp_ms=self._stamp_ms or int(time.time() * 1000),
                twist=mean_twist(burst),
                vendor={
                    "mode": state.get("mode"),
                    "gait_type": state.get("gait_type"),
                    "body_height": state.get("body_height"),
                    "rpy": (state.get("imu") or {}).get("rpy"),
                    "samples": self._burst_size,
                    "velocity_rotated_from_world": self._rotate_world_velocity,
                    **self._stamp_provenance,
                },
            )
        except Exception as exc:
            throttle = getattr(self, "_odom_pub_err", None)
            if throttle is None:
                throttle = self._odom_pub_err = _ErrorLogThrottle(every=100)
            should_log, n = throttle.record_error()
            if should_log:
                self.get_logger().warn(f"motus.odom/1 publish failed (n={n}): {exc}")
            return
        throttle = getattr(self, "_odom_pub_err", None)
        if throttle is not None:
            throttle.record_success()
        msg = String()
        msg.data = json.dumps(sample)
        self._motus_odom_pub.publish(msg)

    def _on_odom(self, msg) -> None:
        self._accumulate_odom(msg)
        now = time.monotonic()
        if now - self._last_odom_time < self._ODOM_INTERVAL:
            return
        self._last_odom_time = now

        state = self._format_state(msg)
        with self._lock:
            self._last_state = state
            self._samples += 1
        out = String()
        out.data = json.dumps(state)
        self._odom_pub.publish(out)
        self._publish_motus_odom(state)

    def _on_motion(self, msg) -> None:
        state = {
            "fsm_id":     int(msg.fsm_id),
            "fsm_mode":   int(msg.fsm_mode),
            "task_id":    int(msg.task_id),
            "task_time":  float(msg.task_time),
            "mode":       _SMS.fsm_name(int(msg.fsm_id)),
            "balanced":   bool(_SMS.FSM_MODES.get(int(msg.fsm_id), {}).get("balanced", False)),
            # fsm_mode 0=静态 (switching allowed), 1=动态 (most switches refused).
            "switchable": int(msg.fsm_mode) == 0,
            "ts":         time.time(),
        }
        with self._lock:
            self._last_fsm = state
        out = String()
        out.data = json.dumps(state)
        self._motion_pub.publish(out)

    def get_last_state(self) -> dict:
        with self._lock:
            return dict(self._last_state)

    def get_fsm(self) -> dict:
        """Latest rt/sportmodestate snapshot, or {} if the topic has not been seen."""
        with self._lock:
            return dict(self._last_fsm)


class LocoStatePlugin:
    PREFIX = "loco_state"
    ODOM_AXES = ("vx", "vy", "wz")

    def __init__(self, plugin_config: dict, namespace: str, executor):
        cfg = plugin_config or {}
        self._odom_topic = f"/{namespace}/loco/state"
        self._motus_odom_topic = f"/{namespace}/state/odom"
        self._motion_topic = f"/{namespace}/loco/motion_state"
        self._rotate_world_velocity = bool(cfg.get("rotate_world_velocity", False))
        self._node = _LocoStateNode(
            self._odom_topic,
            self._motion_topic,
            motus_odom_topic=self._motus_odom_topic,
            rotate_world_velocity=self._rotate_world_velocity,
        )
        executor.add_node(self._node)

    def _odom_interface(self) -> dict:
        from common.odom import build_interface
        iface = build_interface(
            provides=self.ODOM_AXES,
            rate_hz=10.0,
            pose_drift="unbounded",
            # 100 ms burst-averaging window (500 Hz -> 10 Hz) + 50 ms publish/scheduling margin.
            timing={"stamp_source": "received", "max_measurement_delay_ms": 150.0},
        )
        iface["topic"] = self._motus_odom_topic
        return iface

    def get_tools(self) -> list:
        return [self._odom_tool(), self._motion_tool()]

    def _odom_tool(self) -> dict:
        return {
            "name": "loco_state",
            "type": "sensor",
            "multiInstance": False,
            "description": (
                f"G1 locomotion state (always active) — mode, velocity, position, body_height, "
                f"foot_force, IMU ({self._odom_topic}) and 10Hz averaged motus.odom/1 twist "
                f"({self._motus_odom_topic}, state/odom for Navi)."
            ),
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [
                {"topic": self._odom_topic, "format": "data/json"},
                {"topic": self._motus_odom_topic, "format": "state/odom"},
            ],
        }

    def _motion_tool(self) -> dict:
        return {
            "name": "loco_motion_state",
            "type": "sensor",
            "multiInstance": False,
            "description": (
                "G1 FSM state from rt/sportmodestate — fsm_id (运控模式), fsm_mode "
                "(0=静态/可切换, 1=动态/拒绝切换), switchable, balanced, task_id/task_time. "
                f"This is the authoritative mode feed. Publishes to {self._motion_topic}"
            ),
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._motion_topic, "format": "data/json"}],
        }

    @property
    def node(self):
        return self._node

    def start(self) -> None:
        pass  # DDS subscription starts in __init__

    def stop(self) -> None:
        pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        tool_name = args.get('_tool_name', '')
        if action == "start":
            if tool_name == 'loco_motion_state':
                return {"state": "running", "topic_out": [{"topic": self._motion_topic, "format": "data/json"}]}
            return {
                "state": "running",
                "topic_out": [
                    {"topic": self._odom_topic, "format": "data/json"},
                    {"topic": self._motus_odom_topic, "format": "state/odom"},
                ],
                "odom_interface": self._odom_interface(),
            }
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            if tool_name == 'loco_motion_state':
                return {"state": "running", "topic_out": [{"topic": self._motion_topic, "format": "data/json"}]}
            return {
                "state": "running",
                "topic_out": [
                    {"topic": self._odom_topic, "format": "data/json"},
                    {"topic": self._motus_odom_topic, "format": "state/odom"},
                ],
                "odom_interface": self._odom_interface(),
                "samples": self._node._samples,
                "odom_burst_samples": self._node._burst_size,
            }
        return None


# ── ACP notify helper (shared by LocoPlugin) ─────────────────────────────────

import os as _os

_LOCO_AGENT_CORE_URL = _os.environ.get("AGENT_CORE_URL", "https://localhost:15678")


def _loco_acp_notify(action_id: str, status: str, result: dict, tool: str = "loco"):
    """POST ACP completion callback to Agent Core."""
    import urllib.request as _urllib
    import ssl as _ssl

    ctx = _ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = _ssl.CERT_NONE
    payload = json.dumps({
        "action_id": action_id, "status": status,
        "result": result, "tool": tool, "ts": time.time(),
    }).encode()
    try:
        req = _urllib.Request(
            f"{_LOCO_AGENT_CORE_URL}/api/acp/complete",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        _urllib.urlopen(req, timeout=5, context=ctx)
    except Exception as e:
        print(f"[Loco] ACP notify failed: {e}")


# ── LocoPlugin (actuator) ────────────────────────────────────────────────────

class LocoPlugin:
    PREFIX = "loco"

    def __init__(self, plugin_config: dict, namespace: str, executor, loco_client, slam_client=None,
                 smart_motion=None, state_node=None, posture_node=None):
        self._client = loco_client
        self._slam_client = slam_client
        self._smart_motion = smart_motion
        self._namespace = namespace
        # Direct clients and the subprocess fallback share the same deadline logic.
        from timed_motion import TimedMotion
        self._fallback_motion = TimedMotion(loco_client) if hasattr(loco_client, "BeginMove") else None
        # _LocoStateNode — authoritative fsm_id/fsm_mode from rt/sportmodestate.
        self._state_node = state_node
        # _LowStateNode — joint-derived posture, needed to tell lying from squatting
        # once the robot is limp (FSM 0/1), where the mode carries no pose info.
        self._posture_node = posture_node
        # Optional streaming velocity actuator (loco_servo); explicit loco actions
        # pause it first so two cards never fight over the same base controller.
        self._loco_servo = None

    def set_loco_servo(self, servo) -> None:
        self._loco_servo = servo

    def _pause_loco_servo(self) -> None:
        servo = getattr(self, "_loco_servo", None)
        if servo is not None:
            try:
                servo.dispatch("pause", {})
            except Exception as exc:
                print(f"[Loco] Failed to pause loco_servo before explicit command: {exc}", flush=True)

    def is_base_available(self) -> dict:
        """Whether explicit loco is idle so loco_servo may safely own the base."""
        smart_motion = getattr(self, "_smart_motion", None)
        if smart_motion is not None:
            try:
                current = smart_motion.get_state()
                return {**current, "available": current.get("base_available") is True}
            except Exception:
                return {"available": False, "reason": "smart_motion state unavailable"}
        fallback_motion = getattr(self, "_fallback_motion", None)
        if fallback_motion is not None and getattr(fallback_motion, "is_active", lambda: False)():
            return {"available": False, "reason": "explicit loco timed move is active"}
        return {"available": True}

    def get_tools(self) -> list:
        tools = [self._loco_tool(), self._switch_mode_tool(), self._switch_mode_expert_tool()]
        if self._smart_motion:
            tools.append(self._motion_events_tool())
        return tools

    def _motion_events_tool(self) -> dict:
        topic = f"/{self._namespace}/safety/motion_events"
        return {
            "name": "motion_events",
            "type": "sensor",
            "multiInstance": False,
            "description": f"SmartMotion safety harness events — motion_start/stop/decelerate/resume, nav_start/paused/resumed/stopped, safety_stop (tilt/foot_airborne/comm_timeout/overheat). Publishes to {topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": topic, "format": "data/json"}],
        }

    def _loco_tool(self) -> dict:
        return {
            "name": "loco",
            "type": "actuator",
            "multiInstance": False,
            "description": "G1 locomotion control — move, stop, set height, get state, wave/shake hand",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["move", "stop_move", "set_stand_height", "get_fsm_id", "get_fsm_mode", "get_balance_mode", "get_swing_height", "get_stand_height", "get_phase", "wave_hand", "shake_hand"],
                        "description": "Action to perform",
                    },
                    "vx":         {"type": "number", "description": "Forward velocity m/s [-1, 1]"},
                    "vy":         {"type": "number", "description": "Lateral velocity m/s [-1, 1]"},
                    "vyaw":       {"type": "number", "description": "Yaw rotation rad/s [-2, 2]"},
                    "duration":   {"type": "number", "description": "Move duration in seconds. 0 or negative = move until explicit stop (default 0)"},
                    "height":     {"type": "number", "description": "Normalized height 0.0-1.0"},
                    "turn":       {"type": "boolean", "description": "Turn while waving (default false)"},
                },
                "required": ["action"],
                "x-completion": {
                    "actions": ["move"],
                    "timeout": 60,
                },
                "x-resource": "base",
                "x-action-params": {
                    "move":             {"params": ["vx", "vy", "vyaw", "duration"], "description": "Move with specified velocities. duration>0 for timed move, 0 or negative for continuous until stop."},
                    "stop_move":        {"params": [],                                 "description": "Stop all movement immediately"},
                    "set_stand_height": {"params": ["height"],                         "description": "Set the robot's standing height (0.0-1.0)"},
                    "get_fsm_id":       {"params": [],                                 "description": "Get current FSM state ID"},
                    "get_fsm_mode":     {"params": [],                                 "description": "Get current FSM mode"},
                    "get_balance_mode": {"params": [],                                 "description": "Get current balance mode"},
                    "get_swing_height": {"params": [],                                 "description": "Get current swing height"},
                    "get_stand_height": {"params": [],                                 "description": "Get current stand height"},
                    "get_phase":        {"params": [],                                 "description": "Get current gait phase (deprecated)"},
                    "wave_hand":        {"params": ["turn"],                           "description": "Perform a waving hand gesture"},
                    "shake_hand":       {"params": [],                                 "description": "Perform a handshake gesture"},
                },
            },
        }

    # ── FSM state groups ────────────────────────────────────────────────────────
    # Official ID table: 专家接口 § 模式ID说明 at
    # https://support.unitree.com/home/zh/G1_developer/sport_services_interface
    #
    #   0 零力矩 / 1 阻尼 / 2 位控下蹲 / 3 位控落座 / 4 锁定站立  → NO balance control
    #   702 躺起 / 706 平衡下蹲、蹲起 / 500 常规运控 / 501 常规运控-3Dof-waist
    #   801 走跑运控 (renumbered to 802 on 29-DoF from ai_sport 8.6.x.x)
    #
    # Two separate ways down from 主运控, and they are NOT interchangeable:
    #   * 706 平衡下蹲、蹲起 — balanced squat (遥控器 L2+A 蹲站切换). Getting back up
    #     goes through 阻尼: 遥控说明 § 模式切换 note 1 says L2+A from 蹲姿 requires
    #     L2+B first, and 蹲姿开机流程 is likewise ① 阻尼 → ⑥ 蹲站切换. So the damp
    #     hop is part of the documented path, not a failure.
    #   * 2/3/4 位控下蹲/落座/锁定站立 — position modes with no balance control.
    #     锁定站立 (L2+UP) then R1+X is the *unbalanced* way to stand and is not
    #     used here; 躺卧站立 (⑤) and 蹲站切换 (⑥) are the balanced ones.
    _LOCO_STATES     = _SMS.LOCO_STATES       # 500/501/801/802 — upright, balanced
    _LIMP_STATES     = _SMS.LIMP_STATES       # 0/1 — limp, posture is ambiguous
    _POSITION_STATES = {2, 3, 4}              # 位控下蹲/落座/锁定站立 — no balance
    _BALANCED_SQUAT  = _SMS.BALANCED_SQUAT    # 706
    _LIE_TO_STAND    = _SMS.LIE_TO_STAND      # 702

    # Physical transitions are slow; the old 15s budget expired mid-motion and the
    # abort then reported failure while the robot was still moving.
    _SQUAT_TIMEOUT = 25.0
    _STAND_TIMEOUT = 45.0

    def _read_fsm(self) -> tuple[int, int | None, str]:
        """Return (fsm_id, fsm_mode, source).

        Prefers the rt/sportmodestate feed, which also carries fsm_mode (0=静态,
        switching allowed / 1=动态, most switches refused). Falls back to the
        GetFsmId RPC when the topic has not been seen, in which case fsm_mode is
        None and the caller cannot check switchability.
        """
        if self._state_node is not None:
            fsm = self._state_node.get_fsm()
            # Stale guard: the feed is ~high rate, anything older than a second
            # means the subscription died and we should not trust it.
            if fsm and (time.time() - fsm.get("ts", 0)) < 1.0:
                return fsm["fsm_id"], fsm["fsm_mode"], "sportmodestate"
        code, fsm_id = self._client.GetFsmId()
        if code != 0:
            return -1, None, "rpc_failed"
        return fsm_id, None, "rpc"

    def _posture(self) -> dict:
        """Joint-derived posture, or {} when the lowstate node is not wired in."""
        if self._posture_node is None:
            return {}
        return self._posture_node.get_posture()


    def _switch_mode_tool(self) -> dict:
        return {
            "name": "switch_mode",
            "type": "actuator",
            "multiInstance": False,
            "description": "G1 safe locomotion mode switch. "
                           "squat2standup=蹲到站(平衡蹲姿706→主运控), standup2squat=站到蹲(主运控→平衡蹲姿706), "
                           "lie2standup=躺起(阻尼/零力矩→主运控), standup2lie=安全躺下(主运控→阻尼), "
                           "emergency_stop=紧急阻尼(任何状态都接受), "
                           "get_current_mode=查询当前模式+姿态. "
                           "注意 蹲站切换(L2+A) 回主运控必须先经过阻尼(L2+B)，驱动已自动包含这一步；"
                           "模式不等于姿态：阻尼下躺和蹲是同一个 fsm_id，"
                           "所以蹲着用 squat2standup、躺着用 lie2standup，姿态请看 posture 工具。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "mode": {
                        "type": "string",
                        "enum": ["lie2standup", "standup2lie", "standup2squat", "squat2standup",
                                 "emergency_stop", "get_current_mode"],
                        "description": "Target mode",
                    },
                },
                "required": ["mode"],
                "x-completion": {
                    "actions": ["lie2standup", "standup2lie", "standup2squat", "squat2standup"],
                    "timeout": 150,
                },
                # Deliberately no x-resource. A posture transition moves the whole
                # body, and nothing else should run during one — undeclared means
                # exclusive against everything, which is exactly right here. This is
                # the same reasoning that keeps switch_mode out of the interrupt
                # sweep in agent-core: aborting a controlled descent partway is how
                # it becomes a fall.
                "x-action-params": {
                    "lie2standup":     {"params": [], "description": "躺起 (阻尼/零力矩 → 主运控)"},
                    "standup2lie":     {"params": [], "description": "安全躺下 (主运控 → 平衡蹲姿 → 阻尼)"},
                    "standup2squat":   {"params": [], "description": "站到蹲 (主运控 → 平衡蹲姿 706)"},
                    "squat2standup":   {"params": [], "description": "蹲到站 (平衡蹲姿 706 → 主运控)"},
                    "emergency_stop":  {"params": [], "description": "紧急阻尼 (任何状态)"},
                    "get_current_mode": {"params": [], "description": "查询当前模式 + 姿态"},
                },
            },
        }

    def _switch_mode_expert_tool(self) -> dict:
        return {
            "name": "switch_mode_expert",
            "type": "actuator",
            "multiInstance": False,
            "description": "G1 locomotion mode switch — directly set FSM mode ID (EXPERT ONLY, bypasses safety checks, robot may fall!). IDs: 0=零力矩, 1=阻尼, 2=位控下蹲, 3=位控落座, 4=锁定站立 (0-4 均无平衡控制), 702=躺起, 706=平衡下蹲/蹲起, 500=常规运控, 501=常规运控-3Dof-waist, 801/802=走跑运控",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "fsm_id": {
                        "type": "integer",
                        "description": "FSM mode ID",
                    },
                },
                "required": ["fsm_id"],
            },
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        if self._smart_motion:
            self._smart_motion.stop(reason="shutdown")
        elif self._fallback_motion:
            self._fallback_motion.stop("shutdown")
        else:
            self._client.StopMove()

    def _acp_wait_move(self, action_id: str):
        """Notify from this action's recorded stop outcome, never a fixed sleep."""
        while True:
            if self._smart_motion:
                outcome = self._smart_motion.get_motion_result(action_id)
            elif self._fallback_motion:
                outcome = self._fallback_motion.get_result(action_id)
            else:
                outcome = self._client.GetMotionResult(action_id)
            if outcome.get("error"):
                _loco_acp_notify(action_id, "error", {"error": outcome["error"]}, tool="loco")
                return
            status = outcome.get("status")
            if status in ("completed", "cancelled", "error"):
                _loco_acp_notify(action_id, status, outcome.get("result", {}), tool="loco")
                return
            time.sleep(0.1)

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            tool_name = args.get("_tool_name", "motion_events")
            if tool_name == "motion_events" and self._smart_motion:
                topic = f"/{self._namespace}/safety/motion_events"
                return {"state": "running", "topic_out": [{"topic": topic, "format": "data/json"}]}
            return None
        if action == "move":
            self._pause_loco_servo()
            from uuid import uuid4
            vx = float(args.get("vx", 0))
            vy = float(args.get("vy", 0))
            vyaw = float(args.get("vyaw", 0))
            duration = float(args.get("duration", 0))
            if not all(math.isfinite(v) for v in (vx, vy, vyaw, duration)):
                return {"error": "Motion parameters must be finite"}
            action_id = f"g1_move_{uuid4().hex[:8]}"
            if self._smart_motion:
                result = self._smart_motion.move(vx, vy, vyaw, duration, action_id=action_id)
            else:
                vx = max(-1.0, min(1.0, vx))
                vy = max(-1.0, min(1.0, vy))
                vyaw = max(-2.0, min(2.0, vyaw))
                if self._fallback_motion:
                    result = self._fallback_motion.start(vx, vy, vyaw, duration, action_id)
                else:
                    result = self._client.TimedMove(vx, vy, vyaw, duration, action_id)
            if duration <= 0:
                # Continuous moves enter a state; keep identity internal so ACP
                # does not register an unbounded pending completion.
                return {key: value for key, value in result.items() if key != "action_id"}
            if duration > 0 and result.get("action_id") == action_id:
                threading.Thread(target=self._acp_wait_move, args=(action_id,), daemon=True).start()
            return result
        elif action == "stop_move":
            self._pause_loco_servo()
            if self._smart_motion:
                return self._smart_motion.stop()
            # Send the movement stop before waiting for navigation RPCs.
            if self._fallback_motion:
                result = self._fallback_motion.stop()
            else:
                ret = self._client.StopMove()
                result = {"ret": ret, "state": "idle" if ret == 0 else "stop_failed"}
                if ret != 0:
                    result["error"] = f"StopMove failed or unconfirmed: code={ret}"
            if self._slam_client:
                try:
                    self._slam_client.PauseNav()
                except Exception:
                    pass
            return result
        elif action in ("switch_mode", "lie2standup", "standup2lie", "standup2squat",
                        "squat2standup", "emergency_stop", "get_current_mode"):
            if action != "get_current_mode":
                self._pause_loco_servo()
            # x-action-params split: action is the mode directly
            # Legacy: action == "switch_mode" with mode in args
            mode = action if action != "switch_mode" else args.get("mode", "")

            # 阻尼 is the guaranteed fallback mode — the vendor doc states it can
            # always be entered, so emergency_stop must not be gated on anything.
            if mode == "emergency_stop":
                ret = self._client.Damp()
                return {"ret": ret, "mode": "emergency_stop",
                        "warning": "Emergency damp executed regardless of state"}

            current_fsm, fsm_mode, src = self._read_fsm()
            if current_fsm < 0:
                return {"error": "Cannot read current FSM state. Aborting for safety."}

            posture = self._posture()

            def _state(extra: dict | None = None) -> dict:
                out = {"fsm_id": current_fsm, "fsm": _SMS.fsm_name(current_fsm),
                       "fsm_mode": fsm_mode, "source": src}
                if posture:
                    out["posture"] = posture.get("posture")
                    out["posture_detail"] = posture
                if extra:
                    out.update(extra)
                return out

            if mode == "get_current_mode":
                return _state({"description": _SMS.fsm_describe(current_fsm)})

            # fsm_mode 1 = 动态: the controller itself refuses most switches while the
            # robot is mid-motion. Honour it instead of firing and timing out.
            if fsm_mode == 1:
                return _state({"error": "Robot is in a dynamic state (fsm_mode=1) and refuses "
                                        "mode switches. Wait for it to settle, or use "
                                        "emergency_stop, which is always accepted."})

            if mode == "standup2squat":
                if current_fsm == self._BALANCED_SQUAT:
                    return _state({"info": "Robot is already in a balanced squat"})
                if current_fsm not in self._LOCO_STATES:
                    return _state({"error": "Balanced squat (706) is only reachable from 主运控 "
                                            f"({sorted(self._LOCO_STATES)}). Stand up first."})
                self._client.StopMove()
                import time as _time; _time.sleep(1.0)
                # StandUp2Squat() sets FSM 706 — NOT 2. FSM 2 is 位控下蹲, which the
                # Python SDK has no method for at all.
                steps = [("StandUp2Squat", self._BALANCED_SQUAT, "standup2squat", self._SQUAT_TIMEOUT)]
                return self._async_fsm(mode, steps)

            elif mode == "squat2standup":
                if current_fsm in self._LOCO_STATES:
                    return _state({"info": "Robot is already standing"})
                # 遥控说明 § 模式切换 note 1: after L2+A drops from 主运控 to 蹲姿,
                # getting back to 主运控 requires L2+B (阻尼) FIRST and then L2+A
                # again — 706 does not toggle straight back. The documented
                # 蹲姿开机流程 is the same two steps: ① 阻尼 → ⑥ 蹲站切换.
                # So always hop through damp, whether we sit at 706 or are already
                # limp. Damp() from 阻尼 is a no-op and its poll passes immediately.
                if current_fsm == self._BALANCED_SQUAT or current_fsm in self._LIMP_STATES:
                    if posture and posture.get("posture") == "lying":
                        return _state({"error": "Posture reads as lying, not squatting — "
                                                "use lie2standup (躺卧站立) instead."})
                    steps = [("Damp", 1, "damp", 10.0),
                             ("Squat2StandUp", self._LOCO_STATES, "squat2standup",
                              self._STAND_TIMEOUT)]
                    return self._async_fsm(mode, steps)
                return _state({"error": f"Cannot stand up from {_SMS.fsm_name(current_fsm)}"})

            elif mode == "lie2standup":
                if current_fsm in self._LOCO_STATES:
                    return _state({"info": "Robot is already standing"})
                if current_fsm not in self._LIMP_STATES:
                    return _state({"error": f"躺起 (702) expects the robot limp on the ground "
                                            f"(FSM 0/1), but it is in {_SMS.fsm_name(current_fsm)}."})
                if posture and posture.get("posture") == "squat":
                    return _state({"error": "Posture reads as a folded squat, not lying flat — "
                                            "use squat2standup (蹲站切换) instead."})
                # 躺倒开机流程: ① 阻尼 → ⑤ 躺卧站立. Damp first unconditionally; from
                # 阻尼 it is a no-op whose poll passes at once.
                steps = [("Damp", 1, "damp", 10.0)]
                # Lie2StandUp() sets FSM 702 (躺起) — it does not jump straight to 500.
                # Wait for 702 to latch, then for the controller to carry it to 主运控.
                steps.append(("Lie2StandUp", self._LIE_TO_STAND, "lie2standup", self._SQUAT_TIMEOUT))
                steps.append(("Start", self._LOCO_STATES, "start", self._STAND_TIMEOUT))
                return self._async_fsm(mode, steps)

            elif mode == "standup2lie":
                if current_fsm in self._LIMP_STATES:
                    return _state({"info": "Robot is already limp on the ground"})
                if current_fsm in self._LOCO_STATES:
                    self._client.StopMove()
                    import time as _time; _time.sleep(1.0)
                    steps = [("StandUp2Squat", self._BALANCED_SQUAT, "standup2squat", self._SQUAT_TIMEOUT),
                             ("Damp", 1, "damp", 10.0)]
                    return self._async_fsm(mode, steps)
                if current_fsm in (self._BALANCED_SQUAT, self._LIE_TO_STAND) or \
                        current_fsm in self._POSITION_STATES:
                    steps = [("Damp", 1, "damp", 10.0)]
                    return self._async_fsm(mode, steps)
                return _state({"error": f"Cannot lie down from {_SMS.fsm_name(current_fsm)}. "
                                        f"Use emergency_stop if needed."})

            else:
                # damp / zero_torque are deliberately not exposed. They are raw
                # primitives with no posture handling, and reaching them is always
                # part of a larger transition — standup2lie ends there, and
                # squat2standup / lie2standup hop through 阻尼 on the way up. The
                # sequences do it in order on their own. emergency_stop covers the
                # one case a caller legitimately needs 阻尼 directly.
                return {"error": f"Unknown mode: {mode}. Available: lie2standup, standup2lie, "
                                 f"standup2squat, squat2standup, emergency_stop, "
                                 f"get_current_mode"}
        elif action == "switch_mode_expert":
            self._pause_loco_servo()
            fid = int(args.get("fsm_id", 0))
            ret = self._client.SetFsmId(fid)
            return {"ret": ret, "fsm_id": fid}
        elif action == "set_stand_height":
            h = max(0.0, min(1.0, float(args.get("height", 0.5))))
            ret = self._client.SetStandHeight(h)
            return {"ret": ret, "height": h}
        elif action == "get_fsm_id":
            code, fsm_id = self._client.GetFsmId()
            return {"ret": code, "fsm_id": fsm_id}
        elif action == "get_fsm_mode":
            code, fsm_mode = self._client.GetFsmMode()
            return {"ret": code, "fsm_mode": fsm_mode}
        elif action == "get_balance_mode":
            code, balance_mode = self._client.GetBalanceMode()
            return {"ret": code, "balance_mode": balance_mode}
        elif action == "get_swing_height":
            code, swing_height = self._client.GetSwingHeight()
            return {"ret": code, "swing_height": swing_height}
        elif action == "get_stand_height":
            code, stand_height = self._client.GetStandHeight()
            return {"ret": code, "stand_height": stand_height}
        elif action == "get_phase":
            code, phase = self._client.GetPhase()
            return {"ret": code, "phase": phase}
        elif action == "wave_hand":
            turn = bool(args.get("turn", False))
            ret  = self._client.WaveHand(turn)
            return {"ret": ret, "turn": turn}
        elif action == "shake_hand":
            ret = self._client.ShakeHand()
            return {"ret": ret}
        return None

    # ── FSM sequence helper ───────────────────────────────────────────────────

    def _run_fsm_sequence(self, steps: list) -> dict:
        """Execute FSM sequence in subprocess (no GIL contention).
        steps = [(method_name, target_fsm_id_to_poll, step_name), ...]"""
        result = self._client.RunFsmSequence(steps, interval=1.0, step_timeout=15.0)
        if result is None:
            return {"error": "RPC timeout during sequence execution"}
        return result

    def _async_fsm(self, mode: str, steps: list) -> dict:
        """Launch FSM sequence asynchronously, return action_id immediately."""
        from uuid import uuid4
        action_id = f"g1_fsm_{uuid4().hex[:8]}"
        threading.Thread(
            target=self._acp_fsm_sequence,
            args=(action_id, mode, steps),
            daemon=True,
        ).start()
        return {"status": "executing", "mode": mode, "action_id": action_id}

    def _acp_fsm_sequence(self, action_id: str, mode: str, steps: list):
        """Background thread: execute FSM sequence, then fire ACP callback.

        The callback must go out on every path. An exception escaping here would
        leave agent-core's barrier waiting out the full 150s x-completion timeout
        for a sequence that already died.
        """
        try:
            result = self._run_fsm_sequence(steps)
        except Exception as e:
            result = {"error": f"{type(e).__name__}: {e}"}
        status = "error" if result.get("error") else "completed"
        _loco_acp_notify(action_id, status, {"mode": mode, **result}, tool="switch_mode")


# ── AsrPlugin (sensor) ───────────────────────────────────────────────────────

class _AsrNode(Node):
    """Subscribes to DDS rt/audio_msg (String_) and republishes ASR results to ROS2."""

    def __init__(self, topic: str):
        super().__init__("g1_asr")
        self._topic = topic
        self._pub = self.create_publisher(String, topic, _LOW_LAT_QOS)
        self._last_index: int = -1

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
            sub = ChannelSubscriber("rt/audio_msg", String_)
            sub.Init(self._on_msg, 10)
            self.get_logger().info(f"AsrNode subscribed rt/audio_msg → {topic}")
        except Exception as e:
            self.get_logger().warn(f"AsrNode: failed to subscribe rt/audio_msg: {e}")

    def _on_msg(self, msg) -> None:
        try:
            payload = json.loads(msg.data_)
        except (json.JSONDecodeError, AttributeError):
            return
        # Deduplicate by index
        idx = payload.get("index", -1)
        if idx == self._last_index:
            return
        self._last_index = idx

        out = String()
        out.data = json.dumps(payload)
        self._pub.publish(out)


class AsrPlugin:
    PREFIX = "asr"

    def __init__(self, plugin_config: dict, namespace: str, executor):
        self._topic = f"/{namespace}/asr/text"
        self._node = _AsrNode(self._topic)
        executor.add_node(self._node)

    def get_tool(self) -> dict:
        return {
            "name": "asr",
            "type": "sensor",
            "multiInstance": False,
            "description": (
                "G1 built-in ASR — offline speech recognition results "
                "(text, angle, confidence, emotion). "
                f"Publishes to {self._topic}"
            ),
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._topic, "format": "data/json"}],
        }

    def start(self) -> None:
        pass  # Passive DDS subscription, started in __init__

    def stop(self) -> None:
        pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": "running", "topic_out": [{"topic": self._topic, "format": "data/json"}]}
        return None


# ── ArmActionPlugin (actuator) ───────────────────────────────────────────────

_ARM_ACTION_MAP = {
    "release arm":    99,
    "two-hand kiss":  11,
    "left kiss":      12,
    "right kiss":     13,
    "hands up":       15,
    "clap":           17,
    "high five":      18,
    "hug":            19,
    "heart":          20,
    "right heart":    21,
    "reject":         22,
    "right hand up":  23,
    "x-ray":          24,
    "face wave":      25,
    "high wave":      26,
    "shake hand":     27,
}
_ARM_ID_MAP = {v: k for k, v in _ARM_ACTION_MAP.items()}


class ArmActionPlugin:
    PREFIX = "arm"

    def __init__(self, plugin_config: dict, namespace: str, executor, arm_client):
        self._client = arm_client
        self._stream = None
        self._teleop_control = None

    def get_tool(self) -> dict:
        tool = {
            "name": "arm",
            "type": "actuator",
            "multiInstance": False,
            "description": f"G1 arm gestures — execute predefined actions. Available: {', '.join(_ARM_ACTION_MAP)}",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["execute", "release", "list"],
                        "description": "Action to perform",
                    },
                    "gesture":    {"type": "string",  "description": f"Gesture name: {', '.join(_ARM_ACTION_MAP)}"},
                    "action_id":  {"type": "integer", "description": "Gesture ID (alternative to gesture name)"},
                },
                "required": ["action"],
                "x-action-params": {
                    "execute": {"params": ["gesture", "action_id"], "description": "Execute a predefined arm gesture by name or ID"},
                    "release": {"params": [],                       "description": "Release arm to relaxed state"},
                    "list":    {"params": [],                       "description": "List all available arm gestures with IDs"},
                },
            },
        }

        if self._stream is not None:
            motion = self._stream.motion_control
            if getattr(self._stream, 'public_motion_topics', True):
                tool.update(motion.arm_metadata())
            tool['control_interface'] = motion.control_interface('joint_position')
            props = tool['inputSchema']['properties']
            props['action']['enum'] += ['info', 'start', 'stop', 'finish', 'finish_status']
            props.update(instance_id={'type':'string'}, input_topic={'type':'string'},
                         control_interface={'type':'object'}, control_interfaces={'type':'object'},
                         operation_id={'type':'string'}, retry={'type':'boolean'})
        return tool

    def start(self) -> None:
        if self._stream is not None: self._stream.start()

    def stop(self) -> None:
        if self._stream is not None: self._stream.stop()

    def dispatch(self, action: str, args: dict) -> dict | None:
        release = action in ('release', 'finish') or (action == 'execute' and
            (args.get('action_id') == 99 or str(args.get('gesture', '')).strip().lower() == 'release arm'))
        if release and self._teleop_control is not None:
            self._teleop_control.cancel_for_arm_release()
        if action == 'info' and self._stream is not None:
            metadata = (self._stream.motion_control.arm_metadata()
                        if getattr(self._stream, 'public_motion_topics', True) else {})
            return {**self._stream.info(), **metadata,
                    'control_interface': self._stream.motion_control.control_interface('joint_position')}
        if self._stream is not None and action in ('info','start','stop','finish','finish_status','release'):
            return self._stream.dispatch(action, args)
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "list":
            return {"actions": [{"id": v, "name": k} for k, v in _ARM_ACTION_MAP.items()]}
        elif action == "execute":
            action_id = None
            if "action_id" in args:
                action_id = int(args["action_id"])
            elif "gesture" in args:
                action_id = _ARM_ACTION_MAP.get(args["gesture"].lower().strip())
                if action_id is None:
                    return {"error": f"Unknown gesture: {args['gesture']}. Available: {list(_ARM_ACTION_MAP)}"}
            else:
                return {"error": "Provide 'gesture' name or 'action_id'"}
            if self._stream is not None:
                if action_id == 99:
                    return self._stream.dispatch('release', args)
                with self._stream.legacy():
                    ret = self._client.ExecuteAction(action_id)
            else:
                ret = self._client.ExecuteAction(action_id)
            return {"ret": ret, "action_id": action_id, "gesture": _ARM_ID_MAP.get(action_id, "unknown")}
        elif action == "release":
            ret = self._client.ExecuteAction(99)
            return {"ret": ret, "action_id": 99, "gesture": "release arm"}
        return None


# ── StatePlugin (sensor) ─────────────────────────────────────────────────────

class _LowStateNode(Node):
    """Publishes shared LowState plus independent BMS/mainboard DDS telemetry."""

    _IMU_INTERVAL    = 0.05  # 20 Hz throttle for IMU
    _BMS_INTERVAL    = 1.0   # 1 Hz throttle for BMS
    _MAINBOARD_INTERVAL = 2.0  # 0.5 Hz throttle for mainboard

    def __init__(self, imu_topic: str, battery_topic: str, joints_topic: str, mainboard_topic: str, *, low_state):
        super().__init__("g1_low_state")
        self._imu_pub       = self.create_publisher(String, imu_topic,       _LOW_LAT_QOS)
        self._battery_pub   = self.create_publisher(String, battery_topic,   _LOW_LAT_QOS)
        self._joints_pub    = self.create_publisher(String, joints_topic,    _LOW_LAT_QOS)
        self._mainboard_pub = self.create_publisher(String, mainboard_topic, _LOW_LAT_QOS)
        self._last_imu:     dict = {}
        self._last_battery: dict = {}
        self._last_posture: dict = {}
        self._lock = threading.Lock()
        self._low_state = low_state
        self._last_lowstate_sample = None
        self._state_samples = 0
        self._last_bms_time:       float = 0.0
        self._last_mainboard_time: float = 0.0

        self.create_timer(self._IMU_INTERVAL, self._poll_state)

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import BmsState_
            bms_sub = ChannelSubscriber("rt/lf/bmsstate", BmsState_)
            bms_sub.Init(self._on_bms, 10)
            self.get_logger().info(f"LowStateNode subscribed rt/lf/bmsstate → {battery_topic}")
        except Exception as e:
            self.get_logger().warn(f"LowStateNode: failed to subscribe rt/lf/bmsstate: {e}")

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import MainBoardState_
            mb_sub = ChannelSubscriber("rt/lf/mainboardstate", MainBoardState_)
            mb_sub.Init(self._on_mainboard, 10)
            self.get_logger().info(f"LowStateNode subscribed rt/lf/mainboardstate → {mainboard_topic}")
        except Exception as e:
            self.get_logger().warn(f"LowStateNode: failed to subscribe rt/lf/mainboardstate: {e}")

    def _poll_state(self) -> None:
        sample = self._low_state.snapshot()
        if (sample is None or sample is self._last_lowstate_sample
                or not 0 <= time.monotonic_ns()-sample.sampled_ns <= 200_000_000):
            return
        self._last_lowstate_sample = sample
        self._on_state(sample.message)

    def _on_state(self, msg) -> None:
        imu = msg.imu_state
        imu_data = {
            "quaternion":    list(imu.quaternion),
            "gyroscope":     list(imu.gyroscope),
            "accelerometer": list(imu.accelerometer),
            "rpy":           list(imu.rpy),
            "temperature":   float(imu.temperature),
        }
        with self._lock:
            self._last_imu = imu_data

        imu_out = String()
        imu_out.data = json.dumps(imu_data)
        self._imu_pub.publish(imu_out)

        # One 20 Hz timer; every second new sample publishes joints at 10 Hz.
        self._state_samples += 1
        if self._state_samples % 2:
            joints = []
            for i, m in enumerate(msg.motor_state):
                joints.append({
                    "idx": i,
                    "q": round(float(m.q), 4),
                    "dq": round(float(m.dq), 4),
                    "tau": round(float(m.tau_est), 3),
                    "temp": list(m.temperature),
                })
            joints_out = String()
            joints_out.data = json.dumps({"joints": joints, "imu_quat": list(msg.imu_state.quaternion)})
            self._joints_pub.publish(joints_out)

            posture = self._estimate_posture(msg)
            with self._lock:
                self._last_posture = posture

    # ── Posture estimation ──────────────────────────────────────────────────
    # The FSM ID reports the *control mode*, not the pose. In the unbalanced modes
    # (0 zero_torque / 1 damp) the robot is limp, and lying flat vs. folded into a
    # squat are the same FSM ID — so the pose has to be read off the joints.
    #
    # G1 29-DoF leg indices (unitree_hg motor order).
    _J_HIP_PITCH = (0, 6)
    _J_KNEE      = (3, 9)

    # Calibrated against a real G1 (10.100.129.168) sitting in a collapsed squat:
    # knee 2.90 rad, hip_pitch -2.53 rad, torso pitch 29°, |tau| 0.26 N·m.
    # Standing/lying bounds are derived from the kinematics, not measured — hence
    # the raw values are always returned so a caller can second-guess the label.
    _KNEE_FOLDED_RAD   = 1.5   # above this the knee is deeply flexed
    _KNEE_EXTENDED_RAD = 0.6   # below this the leg is essentially straight
    _TORSO_TILT_DEG    = 50.0  # beyond this the torso is closer to horizontal
    _LOADED_TAU_NM     = 5.0   # above this the joint is actively holding, not limp

    def _estimate_posture(self, msg) -> dict:
        try:
            motors = msg.motor_state
            knees = [float(motors[i].q) for i in self._J_KNEE]
            hips  = [float(motors[i].q) for i in self._J_HIP_PITCH]
            taus  = [abs(float(motors[i].tau_est)) for i in self._J_KNEE]
            roll, pitch, _yaw = (math.degrees(v) for v in tuple(msg.imu_state.rpy)[:3])
        except (AttributeError, IndexError, TypeError, ValueError) as e:
            return {"posture": "unknown", "reason": f"cannot read joints/imu: {e}"}

        knee = sum(knees) / len(knees)
        hip  = sum(hips) / len(hips)
        tau  = sum(taus) / len(taus)
        tilt = max(abs(roll), abs(pitch))

        if tilt > self._TORSO_TILT_DEG:
            posture = "lying"
        elif knee > self._KNEE_FOLDED_RAD:
            posture = "squat"
        elif knee < self._KNEE_EXTENDED_RAD:
            posture = "standing"
        else:
            posture = "crouched"

        return {
            "posture":    posture,
            "loaded":     tau > self._LOADED_TAU_NM,
            "knee_rad":   round(knee, 3),
            "hip_pitch_rad": round(hip, 3),
            "knee_tau_nm": round(tau, 2),
            "torso_roll_deg":  round(roll, 1),
            "torso_pitch_deg": round(pitch, 1),
            "ts": time.time(),
        }

    def get_posture(self) -> dict:
        """Latest joint-derived posture estimate, or {} if rt/lowstate has not arrived."""
        with self._lock:
            return dict(self._last_posture)

    def _on_bms(self, msg) -> None:
        now = time.monotonic()
        if now - self._last_bms_time < self._BMS_INTERVAL:
            return
        self._last_bms_time = now

        bms_data = {
            "soc":         int(msg.soc),
            "soh":         int(msg.soh),
            "current":     int(msg.current),
            "voltage":     [int(v) for v in msg.bmsvoltage if v > 0],
            "cell_vol":    [int(v) for v in msg.cell_vol if v > 0],
            "temperature": [int(t) for t in msg.temperature if t > 0],
            "cycle":       int(msg.cycle),
        }
        with self._lock:
            self._last_battery = bms_data

        bat_out = String()
        bat_out.data = json.dumps(bms_data)
        self._battery_pub.publish(bat_out)

    def _on_mainboard(self, msg) -> None:
        now = time.monotonic()
        if now - self._last_mainboard_time < self._MAINBOARD_INTERVAL:
            return
        self._last_mainboard_time = now

        mb_data = {
            "temperature": [int(t) for t in msg.temperature if t > 0],
            "fan_state":   [int(f) for f in msg.fan_state],
            "value":       [round(float(v), 2) for v in msg.value if v != 0.0],
            "state":       [int(s) for s in msg.state if s > 0],
        }
        mb_out = String()
        mb_out.data = json.dumps(mb_data)
        self._mainboard_pub.publish(mb_out)


class StatePlugin:
    PREFIX = "state"

    def __init__(self, plugin_config: dict, namespace: str, executor, *, low_state):
        self._imu_topic       = f"/{namespace}/state/imu"
        self._battery_topic   = f"/{namespace}/state/battery"
        self._joints_topic    = f"/{namespace}/state/joints"
        self._mainboard_topic = f"/{namespace}/state/mainboard"
        self._node = _LowStateNode(self._imu_topic, self._battery_topic, self._joints_topic, self._mainboard_topic,
                                   low_state=low_state)
        executor.add_node(self._node)

    def get_tools(self) -> list:
        return [self._imu_tool(), self._battery_tool(), self._joints_tool(), self._mainboard_tool(),
                self._posture_tool(), self._model_tool()]

    @property
    def node(self):
        return self._node

    def _posture_tool(self) -> dict:
        return {
            "name": "posture",
            "type": "sensor",
            "multiInstance": False,
            "description": (
                "G1 physical posture derived from joint angles + IMU — standing / squat / "
                "crouched / lying, plus knee_rad, hip_pitch_rad, knee_tau_nm, torso tilt and "
                "whether the joints are actively loaded. Use this when the FSM mode is "
                "0 (zero_torque) or 1 (damp): those modes are limp and cannot distinguish "
                "lying from squatting. On-demand query, does not publish."
            ),
            "inputSchema": {"type": "object", "properties": {}},
        }

    def _imu_tool(self) -> dict:
        return {
            "name": "imu",
            "type": "sensor",
            "multiInstance": False,
            "description": f"G1 IMU sensor — quaternion, gyroscope, accelerometer, rpy, temperature. Publishes to {self._imu_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._imu_topic, "format": "data/json"}],
        }

    def _battery_tool(self) -> dict:
        return {
            "name": "battery",
            "type": "sensor",
            "multiInstance": False,
            "description": f"G1 BMS battery — SOC%, SOH%, current(mA), voltage, cell voltages, temperature, charge cycles. Publishes at 1Hz to {self._battery_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._battery_topic, "format": "data/json"}],
        }

    def _joints_tool(self) -> dict:
        return {
            "name": "joints",
            "type": "sensor",
            "multiInstance": False,
            "description": f"G1 joint states — 35 motors with position(q), velocity(dq), torque(tau), temperature. Publishes at 10Hz to {self._joints_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._joints_topic, "format": "sensor/skeleton"}],
        }

    def _mainboard_tool(self) -> dict:
        return {
            "name": "mainboard",
            "type": "sensor",
            "multiInstance": False,
            "description": f"G1 mainboard state — temperature, fan state, system values. Publishes at 0.5Hz to {self._mainboard_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._mainboard_topic, "format": "data/json"}],
        }

    def _model_tool(self) -> dict:
        return {
            "name": "model",
            "type": "resource",
            "multiInstance": False,
            "description": "G1 robot URDF model for 3D visualization — kinematic chain with joint origins, axes, and limits",
            "inputSchema": {"type": "object", "properties": {}},
        }

    def start(self) -> None:
        pass  # DDS subscription starts in __init__

    def stop(self) -> None:
        pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "posture":
            posture = self._node.get_posture()
            if not posture:
                return {"error": "No rt/lowstate data yet — posture unavailable"}
            return posture
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            tool_name = args.get('_tool_name', '')
            topic_map = {
                'imu':       (self._imu_topic,      'data/json'),
                'battery':   (self._battery_topic,  'data/json'),
                'joints':    (self._joints_topic,   'sensor/skeleton'),
                'mainboard': (self._mainboard_topic,'data/json'),
            }
            if tool_name in topic_map:
                topic, fmt = topic_map[tool_name]
                return {"state": "running", "topic_out": [{"topic": topic, "format": fmt}]}
            if tool_name == 'posture':
                return self._node.get_posture() or {"state": "running"}
            return {"state": "running"}
        if action == "model":
            from pathlib import Path
            urdf_path = Path(__file__).parent / "resource" / "g1_model.urdf"
            if urdf_path.exists():
                return {"urdf": urdf_path.read_text()}
            return {"error": "URDF model file not found"}
        return None


# ── LidarPlugin (sensor) ─────────────────────────────────────────────────────

LIDAR_CLOUD_INTERVAL = 0.05      # 20 Hz max (source is ~10Hz, allow headroom)


class _LidarNode(Node):
    """Subscribes to DDS utlidar PointCloud2 and republishes with gravity alignment."""

    def __init__(self, cloud_topic: str):
        super().__init__("g1_lidar")
        from std_msgs.msg import UInt8MultiArray
        self._cloud_pub = self.create_publisher(UInt8MultiArray, cloud_topic, _LOW_LAT_QOS)
        self._last_cloud_time: float = 0.0
        self._imu_roll:  float = 0.0
        self._imu_pitch: float = 0.0

        # Diagnostics (printed every N frames)
        self._cb_count: int = 0         # total DDS callbacks received
        self._cb_accepted: int = 0      # passed throttle
        self._cb_dropped: int = 0       # queue full
        self._cb_first_time: float = 0.0
        self._worker_count: int = 0
        self._worker_total_ms: float = 0.0

        # Worker thread for point cloud processing (keeps DDS receive thread unblocked)
        self._cloud_queue: queue.Queue = queue.Queue(maxsize=10)
        self._worker = threading.Thread(target=self._process_loop, daemon=True, name="lidar_worker")
        self._worker.start()

        # Subscribe DDS PointCloud2
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
            self._cloud_sub = ChannelSubscriber("rt/utlidar/cloud_livox_mid360", PointCloud2_)
            self._cloud_sub.Init(self._on_cloud, 1)  # queueLen=1: use BQueue to avoid blocking DDS receive thread (which delays RPC responses)
            self.get_logger().info(f"LidarNode subscribed rt/utlidar/cloud_livox_mid360 → {cloud_topic}")
        except Exception as e:
            self.get_logger().warn(f"LidarNode: failed to subscribe cloud: {e}")

        # Subscribe DDS Livox IMU for gravity alignment (co-located with lidar)
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import Imu_
            self._livox_imu_sub = ChannelSubscriber("rt/utlidar/imu_livox_mid360", Imu_)
            self._livox_imu_sub.Init(self._on_livox_imu, 10)
            self.get_logger().info("LidarNode subscribed rt/utlidar/imu_livox_mid360 for gravity alignment")
        except Exception as e:
            self.get_logger().warn(f"LidarNode: failed to subscribe Livox IMU: {e}")

    def _on_cloud(self, msg) -> None:
        """DDS callback — throttle and enqueue for worker thread.
        Runs directly in CycloneDDS receive thread (queueLen=0).
        """
        self._cb_count += 1
        now = time.monotonic()
        if now - self._last_cloud_time < LIDAR_CLOUD_INTERVAL:
            return
        self._last_cloud_time = now
        self._cb_accepted += 1

        if self._cb_first_time == 0.0:
            self._cb_first_time = now

        point_step = msg.point_step
        total_points = msg.width * msg.height
        data = msg.data if isinstance(msg.data, (bytes, bytearray)) else bytes(msg.data)

        # Non-blocking put; drop frame if worker is busy
        try:
            self._cloud_queue.put_nowait((point_step, total_points, data,
                                         self._imu_roll, self._imu_pitch))
        except queue.Full:
            self._cb_dropped += 1

        # Print stats every 2000 accepted frames (~200s at 10Hz)
        if self._cb_accepted % 2000 == 0:
            elapsed = now - self._cb_first_time
            avg_hz = self._cb_accepted / elapsed if elapsed > 0 else 0
            print(
                f"[lidar:stats] received={self._cb_count} accepted={self._cb_accepted} "
                f"dropped={self._cb_dropped} avg_hz={avg_hz:.1f} "
                f"worker_avg={self._worker_total_ms/max(self._worker_count,1):.1f}ms",
                flush=True
            )

    def _process_loop(self) -> None:
        """Worker thread: gravity alignment + publish (off the DDS receive thread)."""
        import array as _array
        from std_msgs.msg import UInt8MultiArray
        while True:
            item = self._cloud_queue.get()
            if item is None:
                break
            point_step, total_points, data, roll, pitch = item
            t0 = time.monotonic()

            # Apply gravity alignment (returns bytearray, avoids extra copy)
            data = gravity_align_inplace(data, point_step, total_points, roll, pitch)

            # Publish — pre-allocate buffer to avoid header + data concat copy
            header = struct.pack('<II', point_step, total_points)
            buf = bytearray(8 + len(data))
            buf[:8] = header
            buf[8:] = data
            ros_msg = UInt8MultiArray()
            ros_msg.data = _array.array('B', buf)
            self._cloud_pub.publish(ros_msg)

            elapsed_ms = (time.monotonic() - t0) * 1000
            self._worker_count += 1
            self._worker_total_ms += elapsed_ms

    def _on_livox_imu(self, msg) -> None:
        """Compute roll/pitch from Livox IMU accelerometer (co-located with lidar, inverted mount)."""
        import math
        try:
            acc = msg.linear_acceleration
            ax, ay, az = float(acc.x), float(acc.y), float(acc.z)
            # Livox is mounted inverted: flip y,z to get upright-equivalent frame
            self._imu_roll = math.atan2(-ay, -az)
            self._imu_pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
        except Exception:
            pass


class LidarPlugin:
    PREFIX = "lidar"

    def __init__(self, plugin_config: dict, namespace: str, executor):
        self._cloud_topic = f"/{namespace}/lidar/cloud"
        self._node = _LidarNode(self._cloud_topic)
        executor.add_node(self._node)

    def get_tools(self) -> list:
        return [self._cloud_tool()]

    def _cloud_tool(self) -> dict:
        return {
            "name": "lidar_cloud",
            "type": "sensor",
            "multiInstance": False,
            "description": f"Livox Mid-360 full point cloud passthrough at 10Hz. Binary format: [uint32 point_step][uint32 total_points][raw PointCloud2 bytes]. Publishes to {self._cloud_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._cloud_topic, "format": "sensor/pointcloud"}],
            "configSchema": {
                "type": "object",
                "properties": {},
            },
        }

    def start(self) -> None:
        pass  # DDS subscription starts in __init__

    def stop(self) -> None:
        pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": "running", "topic_out": [{"topic": self._cloud_topic, "format": "sensor/pointcloud"}]}
        return None


# ── SpatialPlugin (actuator + sensor) ────────────────────────────────────────

import math
import os
import sqlite3

SPATIAL_POS_INTERVAL = 0.1      # 10 Hz pos_tag publish
SPATIAL_TRAJ_INTERVAL = 3.0     # trajectory sample every 3s
SPATIAL_TRAJ_MIN_DIST = 0.3     # or if moved > 0.3m


class _SpatialDB:
    """SQLite storage for maps, POIs, and trajectory."""

    def __init__(self, db_path: str):
        os.makedirs(os.path.dirname(db_path) if os.path.dirname(db_path) else '.', exist_ok=True)
        self._conn = sqlite3.connect(db_path, check_same_thread=False)
        self._conn.row_factory = sqlite3.Row
        self._migrate()

    def _migrate(self):
        c = self._conn.cursor()
        c.executescript("""
            CREATE TABLE IF NOT EXISTS maps (
                name TEXT PRIMARY KEY,
                pcd_path TEXT NOT NULL,
                created_at REAL DEFAULT (strftime('%s','now')),
                last_used_at REAL DEFAULT 0
            );
            CREATE TABLE IF NOT EXISTS poi (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                name TEXT NOT NULL,
                description TEXT DEFAULT '',
                x REAL NOT NULL, y REAL NOT NULL, yaw REAL DEFAULT 0,
                map_name TEXT NOT NULL,
                created_at REAL DEFAULT (strftime('%s','now')),
                UNIQUE(name, map_name)
            );
            CREATE TABLE IF NOT EXISTS trajectory (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                x REAL NOT NULL, y REAL NOT NULL, yaw REAL DEFAULT 0,
                ts REAL NOT NULL
            );
            CREATE TABLE IF NOT EXISTS meta (
                key TEXT PRIMARY KEY,
                value TEXT
            );
        """)
        self._conn.commit()

    def get_last_used_map(self) -> str | None:
        row = self._conn.execute(
            "SELECT value FROM meta WHERE key='last_used_map'"
        ).fetchone()
        return row['value'] if row else None

    def set_last_used_map(self, name: str):
        self._conn.execute(
            "INSERT OR REPLACE INTO meta (key, value) VALUES ('last_used_map', ?)", (name,)
        )
        self._conn.execute(
            "UPDATE maps SET last_used_at = strftime('%s','now') WHERE name = ?", (name,)
        )
        self._conn.commit()

    def add_map(self, name: str, pcd_path: str):
        self._conn.execute(
            "INSERT OR REPLACE INTO maps (name, pcd_path) VALUES (?, ?)", (name, pcd_path)
        )
        self._conn.commit()

    def list_maps(self) -> list[dict]:
        rows = self._conn.execute("SELECT name, pcd_path, created_at, last_used_at FROM maps ORDER BY last_used_at DESC").fetchall()
        return [dict(r) for r in rows]

    def get_map(self, name: str) -> dict | None:
        row = self._conn.execute("SELECT * FROM maps WHERE name = ?", (name,)).fetchone()
        return dict(row) if row else None

    def add_poi(self, name: str, x: float, y: float, yaw: float, map_name: str, description: str = ""):
        self._conn.execute(
            "INSERT OR REPLACE INTO poi (name, description, x, y, yaw, map_name) VALUES (?, ?, ?, ?, ?, ?)",
            (name, description, x, y, yaw, map_name)
        )
        self._conn.commit()

    def delete_poi(self, name: str, map_name: str) -> bool:
        cur = self._conn.execute("DELETE FROM poi WHERE name = ? AND map_name = ?", (name, map_name))
        self._conn.commit()
        return cur.rowcount > 0

    def list_pois(self, map_name: str) -> list[dict]:
        rows = self._conn.execute(
            "SELECT name, description, x, y, yaw FROM poi WHERE map_name = ? ORDER BY name",
            (map_name,)
        ).fetchall()
        return [dict(r) for r in rows]

    def find_poi(self, query: str, map_name: str) -> dict | None:
        row = self._conn.execute(
            "SELECT name, description, x, y, yaw FROM poi WHERE map_name = ? AND name LIKE ?",
            (map_name, f"%{query}%")
        ).fetchone()
        return dict(row) if row else None

    def add_trajectory(self, x: float, y: float, yaw: float, ts: float):
        self._conn.execute(
            "INSERT INTO trajectory (x, y, yaw, ts) VALUES (?, ?, ?, ?)", (x, y, yaw, ts)
        )
        self._conn.commit()

    def prune_trajectory(self, keep_seconds: float = 3600):
        """Keep only last N seconds of trajectory."""
        self._conn.execute(
            "DELETE FROM trajectory WHERE ts < ?", (time.time() - keep_seconds,)
        )
        self._conn.commit()


def _bearing_label(dx: float, dy: float) -> str:
    """Convert delta (x=forward, y=left) to bearing label."""
    angle = math.atan2(dy, dx)  # radians, 0=forward, pi/2=left
    deg = math.degrees(angle)
    if -22.5 <= deg < 22.5:
        return "front"
    elif 22.5 <= deg < 67.5:
        return "left_front"
    elif 67.5 <= deg < 112.5:
        return "left"
    elif 112.5 <= deg < 157.5:
        return "left_behind"
    elif -67.5 <= deg < -22.5:
        return "right_front"
    elif -112.5 <= deg < -67.5:
        return "right"
    elif -157.5 <= deg < -112.5:
        return "right_behind"
    else:
        return "behind"


class _SlamInfoNode(Node):
    """Subscribes to rt/slam_info, rt/slam_key_info, and mapping point clouds.
    Maintains a 3D voxel map buffer and publishes full map at 1Hz."""

    import numpy as np

    VOXEL_SIZE = 0.05            # 5cm voxel grid for deduplication
    MAP_PUBLISH_INTERVAL = 1.0   # 1 Hz full map publish
    MAP_SAVE_INTERVAL = 5.0      # auto-save PCD every 5s
    MAX_SEND_POINTS = 50000      # max points per publish (downsample if exceeded)
    RECENT_CLOUD_MAX = 50000     # recent cloud ring buffer capacity
    KF_DIST_THRESH = 2.0         # keyframe every 2m movement
    KF_YAW_THRESH = 0.52         # or 30° rotation

    def __init__(self, pos_tag_topic: str, mapping_topic: str, db: _SpatialDB, sc_mgr=None, slam_cloud_topic: str | None = None):
        super().__init__("g1_spatial")
        self._db = db
        self._sc_mgr = sc_mgr  # ScanContextManager (optional)
        self._auto_mapping_cb = None  # set by SpatialPlugin: called once on first localization
        self._pos_tag_pub = self.create_publisher(String, pos_tag_topic, _LOW_LAT_QOS)

        from std_msgs.msg import UInt8MultiArray
        self._mapping_pub = self.create_publisher(UInt8MultiArray, mapping_topic, _LOW_LAT_QOS)

        # slam_cloud: real-time SLAM point cloud passthrough (standard coordinate system)
        self._slam_cloud_pub = None
        self._last_slam_cloud_time: float = 0.0
        SLAM_CLOUD_INTERVAL = 0.2  # 5Hz
        self._slam_cloud_interval = SLAM_CLOUD_INTERVAL
        if slam_cloud_topic:
            self._slam_cloud_pub = self.create_publisher(UInt8MultiArray, slam_cloud_topic, _LOW_LAT_QOS)

        self._current_pose: dict | None = None
        self._map_status: str = "idle"    # idle | mapping | localized
        self._nav_status: dict | None = None
        self._nav_target_name: str | None = None
        self._active_map: str | None = None
        self._lock = threading.Lock()

        self._last_pub_time: float = 0.0
        self._last_traj_time: float = 0.0
        self._last_traj_pose: tuple = (0.0, 0.0)

        # 3D voxel map buffer: dict[(ix,iy,iz)] → (x, y, z)
        self._map_buffer: dict[tuple, tuple] = {}
        self._map_buffer_lock = threading.Lock()
        self._map_buffer_dirty = False  # set True when new points added, False after save

        # Cloud processing queue + background thread (decouples DDS callback from heavy processing)
        self._cloud_queue = queue.Queue(maxsize=50)
        self._cloud_processor_running = True
        self._cloud_processor_thread = threading.Thread(
            target=self._cloud_processor_loop, daemon=True, name="cloud_processor"
        )
        self._cloud_processor_thread.start()

        # Recent cloud ring buffer for discover_map fingerprinting
        self._recent_cloud = _SlamInfoNode.np.zeros((self.RECENT_CLOUD_MAX, 3), dtype=_SlamInfoNode.np.float32)
        self._recent_cloud_count = 0
        self._recent_cloud_write_idx = 0

        # Keyframe tracking for Scan Context
        self._last_kf_pose: tuple = (0.0, 0.0, 0.0)  # (x, y, yaw)

        # Watchdog: detect when point cloud stops arriving
        self._last_cloud_time: float = 0.0
        self._watchdog_cb = None  # set by SpatialPlugin: called when cloud stops
        self._watchdog_timer: threading.Timer | None = None
        self._watchdog_running = False
        self.WATCHDOG_TIMEOUT = 3.0  # seconds without data before triggering restart

        # 1Hz full map publish timer
        self._last_map_publish_time: float = 0.0

        # Auto-save PCD timer
        self._last_map_save_time: float = 0.0
        self._pcd_save_dir: str | None = None  # set by SpatialPlugin when active map is set
        self._save_timer: threading.Timer | None = None
        self._save_timer_running = False

        # Subscribe DDS topics (store refs to prevent GC from killing subscriptions)
        self._dds_subs = []
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
            info_sub = ChannelSubscriber("rt/slam_info", String_)
            info_sub.Init(self._on_slam_info, 10)
            self._dds_subs.append(info_sub)
            self.get_logger().info("SpatialNode subscribed rt/slam_info")
        except Exception as e:
            self.get_logger().warn(f"SpatialNode: failed to subscribe rt/slam_info: {e}")

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
            key_sub = ChannelSubscriber("rt/slam_key_info", String_)
            key_sub.Init(self._on_slam_key_info, 10)
            self._dds_subs.append(key_sub)
            self.get_logger().info("SpatialNode subscribed rt/slam_key_info")
        except Exception as e:
            self.get_logger().warn(f"SpatialNode: failed to subscribe rt/slam_key_info: {e}")

        # Subscribe mapping point clouds (both mapping and relocation modes)
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
            map_cloud_sub = ChannelSubscriber("rt/unitree/slam_mapping/points", PointCloud2_)
            map_cloud_sub.Init(self._on_mapping_cloud, 10)
            self._dds_subs.append(map_cloud_sub)
            self.get_logger().info("SpatialNode subscribed rt/unitree/slam_mapping/points")
        except Exception as e:
            self.get_logger().warn(f"SpatialNode: failed to subscribe mapping points: {e}")

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
            reloc_cloud_sub = ChannelSubscriber("rt/unitree/slam_relocation/points", PointCloud2_)
            reloc_cloud_sub.Init(self._on_mapping_cloud, 10)
            self._dds_subs.append(reloc_cloud_sub)
            self.get_logger().info("SpatialNode subscribed rt/unitree/slam_relocation/points")
        except Exception as e:
            self.get_logger().warn(f"SpatialNode: failed to subscribe relocation points: {e}")

    def _on_slam_info(self, msg) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return

        msg_type = data.get("type", "")

        if msg_type == "pos_info" or msg_type == "mapping_info":
            pose_data = data.get("data", {}).get("currentPose")
            if pose_data:
                q_x = float(pose_data.get("q_x", 0.0))
                q_y = float(pose_data.get("q_y", 0.0))
                q_z = float(pose_data.get("q_z", 0.0))
                q_w = float(pose_data.get("q_w", 1.0))
                yaw = math.atan2(
                    2 * (q_w * q_z + q_x * q_y),
                    1 - 2 * (q_y * q_y + q_z * q_z),
                )
                with self._lock:
                    prev_status = self._map_status
                    self._current_pose = {
                        "x": pose_data["x"],
                        "y": pose_data["y"],
                        "yaw": round(yaw, 3),
                    }
                    if msg_type == "pos_info":
                        self._map_status = "localized"
                    elif msg_type == "mapping_info":
                        self._map_status = "mapping"

                # Auto-transition: localized → mapping (always be mapping)
                # Only fire if transitioning TO localized from a non-mapping state
                if msg_type == "pos_info" and prev_status != "mapping" and prev_status != "localized" and self._auto_mapping_cb:
                    self.get_logger().info("[slam_info] Localized! Triggering auto StartMapping...")
                    try:
                        self._auto_mapping_cb()
                    except Exception as e:
                        self.get_logger().warn(f"[slam_info] auto-mapping callback failed: {e}")

            # Trajectory recording
            self._maybe_record_trajectory()
            # Publish pos_tag
            self._maybe_publish_pos_tag()

        elif msg_type == "ctrl_info":
            ctrl = data.get("data", {})
            progress = ctrl.get("progress", {})
            with self._lock:
                self._nav_status = {
                    "target": self._nav_target_name,
                    "progress": progress.get("completion_percentage", 0),
                    "eta_seconds": progress.get("last_time", 0),
                    "is_arrived": ctrl.get("is_arrived", False),
                    "obstacle": ctrl.get("obsInfo", {}).get("state", False),
                    "is_paused": ctrl.get("stateMachine", {}).get("isPause", False),
                }
                if ctrl.get("is_arrived"):
                    self._nav_status = None
                    self._nav_target_name = None

    def _on_slam_key_info(self, msg) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if data.get("type") == "task_result":
            is_arrived = data.get("data", {}).get("is_arrived", False)
            if is_arrived:
                with self._lock:
                    self._nav_status = None
                    self._nav_target_name = None

    def _on_mapping_cloud(self, msg) -> None:
        """DDS callback: fast enqueue only. Processing happens in separate thread."""
        # Quick extract raw data and enqueue — don't block DDS thread
        try:
            data = bytes(msg.data)
            if len(data) < msg.point_step:
                return

            # Real-time slam_cloud passthrough (throttled)
            if self._slam_cloud_pub is not None:
                now = time.monotonic()
                if now - self._last_slam_cloud_time >= self._slam_cloud_interval:
                    self._last_slam_cloud_time = now
                    self._publish_slam_cloud(msg.fields, msg.point_step, msg.width * msg.height, data)

            self._cloud_queue.put_nowait((msg.fields, msg.point_step, msg.width * msg.height, data))
        except Exception:
            pass  # queue full, drop frame

    def _publish_slam_cloud(self, fields, point_step: int, total_points: int, data: bytes) -> None:
        """Parse SLAM PointCloud2, transform to standard coords, publish as sensor/pointcloud binary."""
        np = _SlamInfoNode.np
        num_points = min(total_points, 20000)
        if len(data) < num_points * point_step:
            num_points = len(data) // point_step
        if num_points == 0:
            return

        # Parse field offsets
        field_map = {}
        for f in fields:
            field_map[f.name] = f.offset
        x_off = field_map.get("x", 0)
        y_off = field_map.get("y", 4)
        z_off = field_map.get("z", 8)

        # Extract x, y, z via numpy
        raw = np.frombuffer(data, dtype=np.uint8, count=num_points * point_step)
        raw = raw.reshape(num_points, point_step)
        sx = raw[:, x_off:x_off+4].view(np.float32).ravel()
        sy = raw[:, y_off:y_off+4].view(np.float32).ravel()
        sz = raw[:, z_off:z_off+4].view(np.float32).ravel()

        # Filter invalid
        valid = (
            np.isfinite(sx) & np.isfinite(sy) & np.isfinite(sz) &
            (np.abs(sx) < 50) & (np.abs(sy) < 50) & (np.abs(sz) < 20)
        )
        sx, sy, sz = sx[valid], sy[valid], sz[valid]
        n = len(sx)
        if n == 0:
            return

        # Transform to standard display coordinates:
        # SLAM output is already in standard coordinate system, pass through directly
        out = np.column_stack([sx, sy, sz]).astype(np.float32)

        # Pack binary: [uint32 point_step=12][uint32 total_points][float32 x,y,z × N]
        header = struct.pack('<II', 12, n)
        from std_msgs.msg import UInt8MultiArray
        ros_msg = UInt8MultiArray()
        ros_msg.data = list(header + out.tobytes())
        self._slam_cloud_pub.publish(ros_msg)

    def _cloud_processor_loop(self):
        """Background thread: processes queued point clouds at its own pace."""
        np = _SlamInfoNode.np
        while self._cloud_processor_running:
            try:
                item = self._cloud_queue.get(timeout=1.0)
            except Exception:
                continue

            fields, point_step, total_points, data = item
            if total_points == 0:
                continue

            # Parse fields
            field_map = {}
            for f in fields:
                field_map[f.name] = (f.offset, f.datatype)
            x_off = field_map.get("x", (0, 7))[0]
            y_off = field_map.get("y", (4, 7))[0]
            z_off = field_map.get("z", (8, 7))[0]

            # Numpy vectorized parsing
            num_points = min(total_points, 20000)
            if len(data) < num_points * point_step:
                num_points = len(data) // point_step

            # Build structured dtype for the point layout
            # Extract x, y, z using byte offsets directly
            raw = np.frombuffer(data, dtype=np.uint8, count=num_points * point_step)
            raw = raw.reshape(num_points, point_step)

            x = raw[:, x_off:x_off+4].view(np.float32).ravel()
            y = raw[:, y_off:y_off+4].view(np.float32).ravel()
            z = raw[:, z_off:z_off+4].view(np.float32).ravel()

            # Filter invalid (NaN and out of range)
            valid = (
                np.isfinite(x) & np.isfinite(y) & np.isfinite(z) &
                (np.abs(x) < 50) & (np.abs(y) < 50) & (np.abs(z) < 20)
            )
            x, y, z = x[valid], y[valid], z[valid]

            if len(x) == 0:
                continue

            pts_arr = np.column_stack([x, y, z]).astype(np.float32)

            # Merge into voxel map buffer (deduplication)
            voxel_size = self.VOXEL_SIZE
            # Vectorized voxel key computation
            ix = (pts_arr[:, 0] / voxel_size).astype(np.int32)
            iy = (pts_arr[:, 1] / voxel_size).astype(np.int32)
            iz = (pts_arr[:, 2] / voxel_size).astype(np.int32)

            with self._map_buffer_lock:
                prev_size = len(self._map_buffer)
                for j in range(len(pts_arr)):
                    key = (int(ix[j]), int(iy[j]), int(iz[j]))
                    if key not in self._map_buffer:
                        self._map_buffer[key] = (float(pts_arr[j, 0]), float(pts_arr[j, 1]), float(pts_arr[j, 2]))
                new_size = len(self._map_buffer)
                if new_size > prev_size:
                    self._map_buffer_dirty = True

            self._last_cloud_time = time.monotonic()
            new_points = new_size - prev_size
            self.get_logger().info(
                f"[mapping_cloud] frame: {len(pts_arr)} pts parsed, "
                f"+{new_points} new voxels, total={new_size}"
            )

            # Update recent cloud ring buffer
            n = len(pts_arr)
            start = self._recent_cloud_write_idx
            cap = self.RECENT_CLOUD_MAX
            if n <= cap:
                end = start + n
                if end <= cap:
                    self._recent_cloud[start:end] = pts_arr
                else:
                    first = cap - start
                    self._recent_cloud[start:cap] = pts_arr[:first]
                    self._recent_cloud[0:n - first] = pts_arr[first:]
                self._recent_cloud_write_idx = (start + n) % cap
                self._recent_cloud_count = min(self._recent_cloud_count + n, cap)
            else:
                self._recent_cloud[:] = pts_arr[-cap:]
                self._recent_cloud_write_idx = 0
                self._recent_cloud_count = cap

            # Keyframe + publish
            self._maybe_add_keyframe(pts_arr)
            self._maybe_publish_full_map()

    def _maybe_record_trajectory(self):
        with self._lock:
            if self._current_pose is None:
                return
            x, y = self._current_pose["x"], self._current_pose["y"]
            yaw = self._current_pose["yaw"]

        now = time.time()
        dx = x - self._last_traj_pose[0]
        dy = y - self._last_traj_pose[1]
        dist = math.sqrt(dx * dx + dy * dy)

        if (now - self._last_traj_time >= SPATIAL_TRAJ_INTERVAL) or (dist >= SPATIAL_TRAJ_MIN_DIST):
            self._last_traj_time = now
            self._last_traj_pose = (x, y)
            self._db.add_trajectory(x, y, yaw, now)

    def _maybe_add_keyframe(self, pts_arr) -> None:
        """Generate Scan Context keyframe if robot moved/rotated enough."""
        if self._sc_mgr is None:
            return
        with self._lock:
            if self._current_pose is None or self._active_map is None:
                return
            x, y = self._current_pose["x"], self._current_pose["y"]
            yaw = self._current_pose["yaw"]
            active_map = self._active_map

        lx, ly, lyaw = self._last_kf_pose
        dx = x - lx
        dy = y - ly
        dist = math.sqrt(dx * dx + dy * dy)
        dyaw = abs(yaw - lyaw)
        if dyaw > math.pi:
            dyaw = 2 * math.pi - dyaw

        if dist >= self.KF_DIST_THRESH or dyaw >= self.KF_YAW_THRESH:
            sc = self._sc_mgr.make_scan_context(pts_arr)
            self._sc_mgr.add_keyframe(active_map, sc, (x, y, 0.0))
            self._last_kf_pose = (x, y, yaw)

    def _maybe_publish_full_map(self) -> None:
        """Publish the full 3D voxel map at 1Hz."""
        np = _SlamInfoNode.np
        now = time.monotonic()
        if now - self._last_map_publish_time < self.MAP_PUBLISH_INTERVAL:
            return
        self._last_map_publish_time = now

        with self._lock:
            pose = self._current_pose
        robot_x = pose["x"] if pose else 0.0
        robot_y = pose["y"] if pose else 0.0
        # The mapping renderer already negates the packet yaw after mapping
        # SLAM +Y to Three.js -Z, so publish the display-frame value.
        robot_yaw = -pose["yaw"] if pose else 0.0

        # Extract points from voxel buffer
        with self._map_buffer_lock:
            if not self._map_buffer:
                return
            all_points = list(self._map_buffer.values())

        pts = np.array(all_points, dtype=np.float32)
        num_points = len(pts)

        # Downsample if too many
        if num_points > self.MAX_SEND_POINTS:
            indices = np.random.choice(num_points, self.MAX_SEND_POINTS, replace=False)
            pts = pts[indices]
            num_points = self.MAX_SEND_POINTS

        # Pack binary: [float32 robot_x, robot_y, robot_yaw][uint8 flags][uint32 N][float32 x,y,z × N]
        # flags: bit0=full_map(1), bit1=has_z(1) → flags = 0x03
        flags = 0x03
        header = struct.pack('<fffBI', robot_x, robot_y, robot_yaw, flags, num_points)
        body = pts.tobytes()

        from std_msgs.msg import UInt8MultiArray
        ros_msg = UInt8MultiArray()
        ros_msg.data = list(header + body)
        self._mapping_pub.publish(ros_msg)

    def _maybe_save_pcd(self) -> None:
        """Auto-save map buffer to PCD file. Called by a recurring timer thread."""
        np = _SlamInfoNode.np

        if not self._pcd_save_dir:
            self.get_logger().debug("[save_pcd] no save dir set")
            self._schedule_save_timer()
            return

        with self._lock:
            active_map = self._active_map
        if not active_map:
            self.get_logger().debug("[save_pcd] no active map")
            self._schedule_save_timer()
            return

        with self._map_buffer_lock:
            if not self._map_buffer or not self._map_buffer_dirty:
                self._schedule_save_timer()
                return
            all_points = list(self._map_buffer.values())
            self._map_buffer_dirty = False

        if len(all_points) < 10:
            self._schedule_save_timer()
            return

        # Write PCD file (ASCII format for simplicity and compatibility)
        pcd_path = os.path.join(self._pcd_save_dir, f"{active_map}.pcd")
        os.makedirs(os.path.dirname(pcd_path), exist_ok=True)
        try:
            pts = np.array(all_points, dtype=np.float32)
            num = len(pts)
            with open(pcd_path, 'w') as f:
                f.write("# .PCD v0.7 - Point Cloud Data\n")
                f.write("VERSION 0.7\n")
                f.write("FIELDS x y z\n")
                f.write("SIZE 4 4 4\n")
                f.write("TYPE F F F\n")
                f.write("COUNT 1 1 1\n")
                f.write(f"WIDTH {num}\n")
                f.write("HEIGHT 1\n")
                f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
                f.write(f"POINTS {num}\n")
                f.write("DATA ascii\n")
                for i in range(num):
                    f.write(f"{pts[i,0]:.4f} {pts[i,1]:.4f} {pts[i,2]:.4f}\n")
            self.get_logger().info(f"Auto-saved PCD: {pcd_path} ({num} points)")
        except Exception as e:
            self.get_logger().warn(f"Failed to save PCD: {e}")

        self._schedule_save_timer()

    def _schedule_save_timer(self):
        """Schedule the next PCD auto-save."""
        if not self._save_timer_running:
            return
        self._save_timer = threading.Timer(self.MAP_SAVE_INTERVAL, self._maybe_save_pcd)
        self._save_timer.daemon = True
        self._save_timer.start()

    def _start_save_timer(self):
        """Start the recurring PCD save timer."""
        self._save_timer_running = True
        self._schedule_save_timer()

    def _stop_save_timer(self):
        """Stop the recurring PCD save timer."""
        self._save_timer_running = False
        if self._save_timer:
            self._save_timer.cancel()
            self._save_timer = None
        self._stop_watchdog()

    def _start_watchdog(self):
        """Start the cloud watchdog that detects when point cloud stops arriving."""
        self._watchdog_running = True
        self._last_cloud_time = time.monotonic()
        self._schedule_watchdog()

    def _stop_watchdog(self):
        """Stop the cloud watchdog."""
        self._watchdog_running = False
        if self._watchdog_timer:
            self._watchdog_timer.cancel()
            self._watchdog_timer = None

    def _schedule_watchdog(self):
        if not self._watchdog_running:
            return
        self._watchdog_timer = threading.Timer(1.0, self._check_watchdog)
        self._watchdog_timer.daemon = True
        self._watchdog_timer.start()

    def _check_watchdog(self):
        """Check if point cloud has stopped arriving. If so, trigger restart."""
        if not self._watchdog_running:
            return
        now = time.monotonic()
        elapsed = now - self._last_cloud_time
        if self._last_cloud_time > 0 and elapsed > self.WATCHDOG_TIMEOUT and self._watchdog_cb:
            self.get_logger().warn(
                f"[watchdog] No point cloud for {elapsed:.1f}s, triggering restart"
            )
            self._last_cloud_time = now  # reset to avoid repeated triggers
            try:
                self._watchdog_cb()
            except Exception as e:
                self.get_logger().warn(f"[watchdog] restart callback failed: {e}")
        self._schedule_watchdog()

    def set_pcd_save_dir(self, path: str):
        """Set the directory for auto-saving PCD files and start the save timer."""
        self._pcd_save_dir = path
        self._start_save_timer()

    def load_pcd_to_buffer(self, pcd_path: str) -> None:
        """Load a PCD file into the voxel map buffer."""
        np = _SlamInfoNode.np
        if not os.path.exists(pcd_path):
            self.get_logger().warn(f"PCD file not found: {pcd_path}")
            return

        points = self._parse_pcd(pcd_path)
        if points is None or len(points) == 0:
            return

        voxel_size = self.VOXEL_SIZE
        with self._map_buffer_lock:
            for i in range(len(points)):
                ix = int(points[i, 0] / voxel_size)
                iy = int(points[i, 1] / voxel_size)
                iz = int(points[i, 2] / voxel_size)
                self._map_buffer[(ix, iy, iz)] = (points[i, 0], points[i, 1], points[i, 2])

        self.get_logger().info(f"Loaded {len(points)} points from PCD, buffer size: {len(self._map_buffer)}")

    def clear_map_buffer(self) -> None:
        """Clear the voxel map buffer."""
        with self._map_buffer_lock:
            self._map_buffer.clear()

    def get_recent_cloud(self):
        """Return recent cloud points as Nx3 numpy array (for discover fingerprinting)."""
        np = _SlamInfoNode.np
        count = min(self._recent_cloud_count, self.RECENT_CLOUD_MAX)
        if count == 0:
            return None
        return self._recent_cloud[:count].copy()

    @staticmethod
    def _parse_pcd(path: str):
        """Parse ASCII/binary PCD file, extract x,y,z columns. Returns Nx3 numpy array."""
        np = _SlamInfoNode.np
        try:
            with open(path, 'rb') as f:
                header_lines = []
                while True:
                    line = f.readline()
                    if not line:
                        return None
                    line_str = line.decode('ascii', errors='ignore').strip()
                    header_lines.append(line_str)
                    if line_str.startswith('DATA'):
                        break

                # Parse header
                fields = []
                num_points = 0
                data_type = "ascii"
                field_sizes = []
                field_types = []
                for hl in header_lines:
                    parts = hl.split()
                    if parts[0] == "FIELDS":
                        fields = parts[1:]
                    elif parts[0] == "SIZE":
                        field_sizes = [int(s) for s in parts[1:]]
                    elif parts[0] == "TYPE":
                        field_types = parts[1:]
                    elif parts[0] == "POINTS":
                        num_points = int(parts[1])
                    elif parts[0] == "DATA":
                        data_type = parts[1].lower()

                if num_points == 0:
                    return None

                # Find x, y, z field indices
                try:
                    xi = fields.index("x")
                    yi = fields.index("y")
                    zi = fields.index("z")
                except ValueError:
                    return None

                if data_type == "ascii":
                    points = []
                    for _ in range(num_points):
                        line = f.readline().decode('ascii', errors='ignore').strip()
                        if not line:
                            break
                        vals = line.split()
                        if len(vals) <= max(xi, yi, zi):
                            continue
                        x = float(vals[xi])
                        y = float(vals[yi])
                        z = float(vals[zi])
                        if x != x or y != y or z != z:
                            continue
                        points.append((x, y, z))
                    return np.array(points, dtype=np.float32) if points else None

                elif data_type == "binary":
                    point_size = sum(field_sizes)
                    raw = f.read(num_points * point_size)
                    if len(raw) < num_points * point_size:
                        num_points = len(raw) // point_size

                    # Compute byte offsets for x, y, z
                    offsets = [0]
                    for s in field_sizes[:-1]:
                        offsets.append(offsets[-1] + s)

                    x_off = offsets[xi]
                    y_off = offsets[yi]
                    z_off = offsets[zi]

                    points = np.zeros((num_points, 3), dtype=np.float32)
                    for i in range(num_points):
                        base = i * point_size
                        points[i, 0] = struct.unpack_from('<f', raw, base + x_off)[0]
                        points[i, 1] = struct.unpack_from('<f', raw, base + y_off)[0]
                        points[i, 2] = struct.unpack_from('<f', raw, base + z_off)[0]

                    # Filter NaN
                    valid = ~np.isnan(points).any(axis=1)
                    return points[valid]

        except Exception:
            return None

    def _maybe_publish_pos_tag(self):
        now = time.monotonic()
        if now - self._last_pub_time < SPATIAL_POS_INTERVAL:
            return
        self._last_pub_time = now

        with self._lock:
            pose = self._current_pose
            map_status = self._map_status
            nav_status = dict(self._nav_status) if self._nav_status else None
            active_map = self._active_map

        if pose is None:
            return

        # Compute nearby tags
        tags_in_range = []
        if active_map:
            pois = self._db.list_pois(active_map)
            for poi in pois:
                dx = poi["x"] - pose["x"]
                dy = poi["y"] - pose["y"]
                dist = math.sqrt(dx * dx + dy * dy)
                if dist <= 20.0:  # only show within 20m
                    # Transform to robot frame for bearing
                    cos_yaw = math.cos(-pose["yaw"])
                    sin_yaw = math.sin(-pose["yaw"])
                    rx = dx * cos_yaw - dy * sin_yaw
                    ry = dx * sin_yaw + dy * cos_yaw
                    tags_in_range.append({
                        "name": poi["name"],
                        "dist": round(dist, 2),
                        "bearing": _bearing_label(rx, ry),
                    })
            tags_in_range.sort(key=lambda t: t["dist"])

        nearest = tags_in_range[0] if tags_in_range else None

        output = {
            "pose": pose,
            "nearest_tag": nearest,
            "tags_in_range": tags_in_range[:5],
            "map_status": map_status,
            "nav_status": nav_status,
        }

        out = String()
        out.data = json.dumps(output)
        self._pos_tag_pub.publish(out)

    def get_pose(self) -> dict | None:
        with self._lock:
            return dict(self._current_pose) if self._current_pose else None

    def set_active_map(self, name: str | None):
        with self._lock:
            self._active_map = name

    def set_map_status(self, status: str):
        with self._lock:
            self._map_status = status

    def set_nav_target(self, name: str | None):
        with self._lock:
            self._nav_target_name = name


class SpatialPlugin:
    PREFIX = "spatial"

    def __init__(self, plugin_config: dict, namespace: str, executor, slam_client, smart_motion=None):
        self._client = slam_client
        self._smart_motion = smart_motion
        self._map_dir = plugin_config.get("map_dir", "/home/unitree")
        os.makedirs(self._map_dir, exist_ok=True)
        db_path = plugin_config.get("db_path", os.path.join(os.path.dirname(__file__), "resource", "spatial.db"))
        self._db = _SpatialDB(db_path)

        # Scan Context manager for auto-discover
        sc_db_path = os.path.join(os.path.dirname(db_path), "scan_context.db")
        from scan_context import ScanContextManager
        self._sc_mgr = ScanContextManager(sc_db_path)

        self._pos_tag_topic = f"/{namespace}/spatial/pos_tag"
        self._mapping_topic = f"/{namespace}/spatial/mapping"
        self._slam_cloud_topic = f"/{namespace}/spatial/slam_cloud"
        self._node = _SlamInfoNode(self._pos_tag_topic, self._mapping_topic, self._db, self._sc_mgr, slam_cloud_topic=self._slam_cloud_topic)
        self._node.set_active_map(self._db.get_last_used_map())
        self._node.set_pcd_save_dir(self._map_dir)
        self._node._auto_mapping_cb = self._on_localized
        self._node._watchdog_cb = None
        # Watchdog disabled — SLAM mapping cloud may not always be available
        # self._node._start_watchdog()
        executor.add_node(self._node)

    def get_tools(self) -> list:
        return [self._spatial_tool(), self._pos_tag_tool(), self._mapping_tool(), self._slam_cloud_tool()]

    def _pos_tag_tool(self) -> dict:
        return {
            "name": "pos_tag",
            "type": "sensor",
            "multiInstance": False,
            "description": f"Spatial position + nearest tags — current pose, nearby POIs with distance/bearing, map/nav status. 10Hz to {self._pos_tag_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._pos_tag_topic, "format": "data/json"}],
        }

    def _mapping_tool(self) -> dict:
        return {
            "name": "slam_mapping",
            "type": "sensor",
            "multiInstance": False,
            "description": f"SLAM 3D mapping visualization — full 3D point cloud map with robot position. Binary format: [float32 robot_x,y,yaw][uint8 flags][uint32 N][float32 x,y,z × N]. 1Hz to {self._mapping_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._mapping_topic, "format": "sensor/mapping"}],
        }

    def _slam_cloud_tool(self) -> dict:
        return {
            "name": "slam_cloud",
            "type": "sensor",
            "multiInstance": False,
            "description": f"Real-time SLAM point cloud at 5Hz in standard coordinate system. Binary format: [uint32 point_step=12][uint32 total_points][float32 x,y,z × N]. Subscribes rt/unitree/slam_mapping/points, transforms and publishes to {self._slam_cloud_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._slam_cloud_topic, "format": "sensor/pointcloud"}],
        }

    def _spatial_tool(self) -> dict:
        return {
            "name": "spatial",
            "type": "actuator",
            "multiInstance": False,
            "description": "Spatial intelligence — place tagging, navigation. Mapping is always active automatically.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start_mapping", "stop_mapping",
                                 "tag_place", "untag_place", "list_tags",
                                 "navigate_to_tag", "navigate_to_pose",
                                 "pause_nav", "resume_nav", "stop_nav"],
                        "description": "Action to perform",
                    },
                    "name":        {"type": "string", "description": "POI tag name"},
                    "description": {"type": "string", "description": "POI description"},
                    "tag_name":    {"type": "string", "description": "Target tag name for navigation"},
                    "x":           {"type": "number", "description": "Target X coordinate (meters)"},
                    "y":           {"type": "number", "description": "Target Y coordinate (meters)"},
                    "yaw":         {"type": "number", "description": "Target yaw (radians)"},
                    "map_name":    {"type": "string", "description": "Map name (for start/stop mapping)"},
                },
                "required": ["action"],
                "x-action-params": {
                    "start_mapping":    {"params": ["map_name"],            "description": "Start SLAM mapping (optional map_name)"},
                    "stop_mapping":     {"params": [],                      "description": "Stop mapping and save the map"},
                    "tag_place":        {"params": ["name", "description"], "description": "Tag current position with a name"},
                    "untag_place":      {"params": ["name"],               "description": "Remove a place tag"},
                    "list_tags":        {"params": [],                     "description": "List all tags with relative positions"},
                    "navigate_to_tag":  {"params": ["tag_name"],           "description": "Navigate to a tagged place"},
                    "navigate_to_pose": {"params": ["x", "y", "yaw"],     "description": "Navigate to coordinates (advanced)"},
                    "pause_nav":        {"params": [],                     "description": "Pause navigation"},
                    "resume_nav":       {"params": [],                     "description": "Resume navigation"},
                    "stop_nav":         {"params": [],                     "description": "Stop and cancel navigation"},
                },
            },
        }

    def _on_localized(self):
        """Called by _SlamInfoNode when SLAM reports localization success.
        Automatically transitions to mapping mode to keep building the map."""
        if self._node._map_status == "mapping":
            return
        print("[SpatialPlugin] _on_localized: SLAM localized, starting mapping to extend map", flush=True)
        code, resp = self._client.StartMapping()
        print(f"[SpatialPlugin] StartMapping after localization → code={code}", flush=True)
        if code == 0:
            self._node.set_map_status("mapping")
            if not self._node._active_map:
                map_name = f"map_{int(time.time())}"
                pcd_path = f"{self._map_dir}/{map_name}.pcd"
                self._node.set_active_map(map_name)
                self._db.add_map(map_name, pcd_path)
                print(f"[SpatialPlugin] Created new map for post-localization mapping: {map_name}", flush=True)
        else:
            print(f"[SpatialPlugin] StartMapping failed after localization: code={code}", flush=True)

    def _on_cloud_timeout(self):
        """Called by watchdog when no point cloud received for WATCHDOG_TIMEOUT seconds.
        Re-subscribe DDS topics (subscription may have been lost)."""
        print("[SpatialPlugin] _on_cloud_timeout: re-subscribing DDS mapping topics", flush=True)
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
            # Re-create subscriptions
            sub1 = ChannelSubscriber("rt/unitree/slam_mapping/points", PointCloud2_)
            sub1.Init(self._node._on_mapping_cloud, 10)
            sub2 = ChannelSubscriber("rt/unitree/slam_relocation/points", PointCloud2_)
            sub2.Init(self._node._on_mapping_cloud, 10)
            # Replace old refs
            self._node._dds_subs = [s for s in self._node._dds_subs
                                    if not hasattr(s, '_topic') or 'points' not in str(getattr(s, '_topic', ''))]
            self._node._dds_subs.extend([sub1, sub2])
            print("[SpatialPlugin] DDS re-subscribed successfully", flush=True)
        except Exception as e:
            print(f"[SpatialPlugin] DDS re-subscribe failed: {e}", flush=True)

    def start(self) -> None:
        """Auto-start mapping on plugin start. Always mapping, always observing."""
        print("[SpatialPlugin] start() called, scheduling auto-mapping in 3s", flush=True)
        def _auto_start():
            time.sleep(3)
            try:
                self._do_auto_mapping()
            except Exception as e:
                print(f"[SpatialPlugin] auto-mapping failed: {e}")
                import traceback
                traceback.print_exc()
        threading.Thread(target=_auto_start, daemon=True).start()

    def stop(self) -> None:
        self._node._stop_save_timer()

    def _do_auto_mapping(self) -> dict:
        """Auto-mapping logic based on current SLAM state:
        - mapping (code 3104 = already mapping) → just ensure active_map is set, don't interrupt
        - localized → StartMapping to extend
        - idle → fingerprint match, then StartMapping
        """
        with self._node._lock:
            status = self._node._map_status
        print(f"[SpatialPlugin] _do_auto_mapping: current status={status}", flush=True)

        if status == "mapping":
            # SLAM is already in mapping mode (started automatically by robot)
            # Don't call StartMapping again (code 3104) — just ensure we track it
            print("[SpatialPlugin] SLAM already mapping, just ensuring active_map is set", flush=True)
            if not self._node._active_map:
                map_name = f"map_{int(time.time())}"
                pcd_path = f"{self._map_dir}/{map_name}.pcd"
                self._node.set_active_map(map_name)
                self._db.add_map(map_name, pcd_path)
                print(f"[SpatialPlugin] Created map entry: {map_name}", flush=True)
            return {"status": "already_mapping", "map_name": self._node._active_map}

        if status == "localized":
            # SLAM finished relocation but not mapping — start mapping to extend
            print("[SpatialPlugin] SLAM localized, calling StartMapping to extend", flush=True)
            code, resp = self._client.StartMapping()
            print(f"[SpatialPlugin] StartMapping() → code={code}", flush=True)
            if code == 0:
                self._node.set_map_status("mapping")
                if not self._node._active_map:
                    map_name = f"map_{int(time.time())}"
                    pcd_path = f"{self._map_dir}/{map_name}.pcd"
                    self._node.set_active_map(map_name)
                    self._db.add_map(map_name, pcd_path)
                    print(f"[SpatialPlugin] Created map entry: {map_name}", flush=True)
                return {"status": "continued", "map_name": self._node._active_map}
            print(f"[SpatialPlugin] StartMapping failed: code={code}, trying fingerprint path", flush=True)
            # Fall through to fingerprint path if StartMapping fails

        # SLAM not localized (idle) — try fingerprint matching
        recent_cloud = self._node.get_recent_cloud()
        cloud_size = len(recent_cloud) if recent_cloud is not None else 0
        print(f"[SpatialPlugin] Fingerprint path: recent_cloud={cloud_size} points")

        if recent_cloud is not None and cloud_size >= 100:
            current_sc = self._sc_mgr.make_scan_context(recent_cloud)
            match = self._sc_mgr.query(current_sc)
            print(f"[SpatialPlugin] Fingerprint query: {match}")

            if match:
                map_name = match["map_name"]
                map_info = self._db.get_map(map_name)
                if map_info:
                    pcd_path = map_info["pcd_path"]
                    print(f"[SpatialPlugin] Matched map '{map_name}', trying InitPose + StartMapping")
                    code, resp = self._client.InitPose(0, 0, 0, 0, 0, 0, 1.0, pcd_path)
                    print(f"[SpatialPlugin] InitPose → code={code}")
                    if code == 0:
                        code2, _ = self._client.StartMapping()
                        print(f"[SpatialPlugin] StartMapping after InitPose → code={code2}")
                        if code2 == 0:
                            self._node.load_pcd_to_buffer(pcd_path)
                            self._node.set_map_status("mapping")
                            self._node.set_active_map(map_name)
                            self._db.set_last_used_map(map_name)
                            return {"status": "found", "map_name": map_name, "pose": match["pose"]}

        # No match or no data — start fresh
        print("[SpatialPlugin] No match, starting new map")
        code, resp = self._client.StartMapping()
        print(f"[SpatialPlugin] StartMapping() → code={code}")
        if code == 0:
            map_name = f"map_{int(time.time())}"
            pcd_path = f"{self._map_dir}/{map_name}.pcd"
            self._node.clear_map_buffer()
            self._node.set_map_status("mapping")
            self._node.set_active_map(map_name)
            self._db.add_map(map_name, pcd_path)
            print(f"[SpatialPlugin] Started new map: {map_name}")
            return {"status": "new", "map_name": map_name}
        return {"error": f"StartMapping failed, code={code}"}

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            tool_name = args.get('_tool_name', '')
            if tool_name == 'mapping':
                return {"state": "running", "topic_out": [{"topic": self._mapping_topic, "format": "sensor/mapping"}]}
            return {"state": "running", "topic_out": [{"topic": self._pos_tag_topic, "format": "data/json"}]}
        if action == "start_mapping":
            map_name = args.get("map_name", f"map_{int(time.time())}")
            code, resp = self._client.StartMapping()
            if code == 0:
                pcd_path = f"{self._map_dir}/{map_name}.pcd"
                self._node.clear_map_buffer()
                self._node.set_map_status("mapping")
                self._node.set_active_map(map_name)
                self._db.add_map(map_name, pcd_path)
                return {"status": "mapping", "map_name": map_name}
            return {"error": f"StartMapping failed, code={code}", "response": resp}

        elif action == "stop_mapping":
            active_map = self._node._active_map
            if not active_map:
                return {"error": "No active map"}
            pcd_path = f"{self._map_dir}/{active_map}.pcd"
            # Save current buffer to PCD before stopping
            self._node._maybe_save_pcd()
            code, resp = self._client.StopMapping(pcd_path)
            self._node.set_map_status("idle")
            if code == 0:
                return {"status": "stopped", "map_name": active_map, "pcd_path": pcd_path}
            return {"error": f"StopMapping failed, code={code}", "response": resp}

        elif action == "tag_place":
            name = args.get("name", "")
            if not name:
                return {"error": "name is required"}
            pose = self._node.get_pose()
            if not pose:
                return {"error": "No current pose available (SLAM not running?)"}
            active_map = self._node._active_map or "default"
            desc = args.get("description", "")
            self._db.add_poi(name, pose["x"], pose["y"], pose["yaw"], active_map, desc)
            return {"status": "tagged", "name": name, "pose": pose, "map": active_map}

        elif action == "untag_place":
            name = args.get("name", "")
            active_map = self._node._active_map or "default"
            if self._db.delete_poi(name, active_map):
                return {"status": "deleted", "name": name}
            return {"error": f"Tag '{name}' not found in map '{active_map}'"}

        elif action == "list_tags":
            active_map = self._node._active_map or "default"
            pois = self._db.list_pois(active_map)
            pose = self._node.get_pose()
            result = []
            for poi in pois:
                entry = {"name": poi["name"], "description": poi["description"], "x": poi["x"], "y": poi["y"]}
                if pose:
                    dx = poi["x"] - pose["x"]
                    dy = poi["y"] - pose["y"]
                    dist = math.sqrt(dx * dx + dy * dy)
                    cos_yaw = math.cos(-pose["yaw"])
                    sin_yaw = math.sin(-pose["yaw"])
                    rx = dx * cos_yaw - dy * sin_yaw
                    ry = dx * sin_yaw + dy * cos_yaw
                    entry["distance"] = round(dist, 2)
                    entry["bearing"] = _bearing_label(rx, ry)
                result.append(entry)
            return {"tags": result, "map": active_map}

        elif action == "navigate_to_tag":
            tag_name = args.get("tag_name", "")
            active_map = self._node._active_map or "default"
            poi = self._db.find_poi(tag_name, active_map)
            if not poi:
                return {"error": f"Tag '{tag_name}' not found", "available": [p["name"] for p in self._db.list_pois(active_map)]}
            yaw = poi.get("yaw", 0)

            # Route through SmartMotion safety harness
            if self._smart_motion:
                result = self._smart_motion.navigate_to(poi["x"], poi["y"], yaw, tag_name)
                if "error" not in result:
                    self._node.set_nav_target(tag_name)
                return result

            # Fallback: direct control
            q_z = math.sin(yaw / 2)
            q_w = math.cos(yaw / 2)
            code, resp = self._client.NavigateTo(poi["x"], poi["y"], 0, 0, 0, q_z, q_w)
            if code == 0:
                self._node.set_nav_target(tag_name)
                return {"status": "navigating", "target": tag_name, "pose": {"x": poi["x"], "y": poi["y"], "yaw": yaw}}
            return {"error": f"NavigateTo failed, code={code}", "response": resp}

        elif action == "navigate_to_pose":
            x = float(args.get("x", 0))
            y = float(args.get("y", 0))
            yaw = float(args.get("yaw", 0))

            # Route through SmartMotion safety harness
            if self._smart_motion:
                result = self._smart_motion.navigate_to(x, y, yaw)
                if "error" not in result:
                    self._node.set_nav_target(f"({x:.1f}, {y:.1f})")
                return result

            # Fallback: direct control
            q_z = math.sin(yaw / 2)
            q_w = math.cos(yaw / 2)
            code, resp = self._client.NavigateTo(x, y, 0, 0, 0, q_z, q_w)
            if code == 0:
                self._node.set_nav_target(f"({x:.1f}, {y:.1f})")
                return {"status": "navigating", "target_pose": {"x": x, "y": y, "yaw": yaw}}
            return {"error": f"NavigateTo failed, code={code}", "response": resp}

        elif action == "pause_nav":
            if self._smart_motion:
                return self._smart_motion.pause_nav()
            code, resp = self._client.PauseNav()
            return {"status": "paused"} if code == 0 else {"error": f"PauseNav failed, code={code}"}

        elif action == "resume_nav":
            if self._smart_motion:
                return self._smart_motion.resume_nav()
            code, resp = self._client.ResumeNav()
            return {"status": "resumed"} if code == 0 else {"error": f"ResumeNav failed, code={code}"}

        elif action == "stop_nav":
            if self._smart_motion:
                result = self._smart_motion.stop_nav()
                self._node.set_nav_target(None)
                return result
            self._client.PauseNav()
            self._node.set_nav_target(None)
            return {"status": "stopped"}

        return None


# ── RealSensePlugin (sensor) ─────────────────────────────────────────────────

RS_COLOR_W, RS_COLOR_H, RS_COLOR_FPS = 1920, 1080, 15
RS_DEPTH_W, RS_DEPTH_H, RS_DEPTH_FPS = 640, 480, 15
RS_JPEG_QUALITY  = 80
RS_DIST_INTERVAL = 0.1  # 10 Hz for distance JSON


class _CameraFrameNode(Node):
    """Cache the existing camera_rgb JPEG stream for persistent capture."""

    def __init__(self, color_topic: str):
        from sensor_msgs.msg import CompressedImage

        super().__init__("g1_camera_frame_cache")
        self._condition = threading.Condition()
        self._sequence = 0
        self._latest = None
        self._subscription = self.create_subscription(
            CompressedImage, color_topic, self._on_frame, QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                durability=DurabilityPolicy.VOLATILE,
            ))

    def _on_frame(self, msg) -> None:
        data = bytes(msg.data)
        image_format = str(msg.format or "jpeg").lower()
        if (("jpeg" not in image_format and "jpg" not in image_format)
                or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9")):
            return
        with self._condition:
            self._sequence += 1
            self._latest = {
                "data": data,
                "received_monotonic": time.monotonic(),
                "frame_sequence": self._sequence,
            }
            self._condition.notify_all()

    def wait_for_frame(self, after_sequence=None, timeout_s=5.0):
        deadline = time.monotonic() + max(0.0, timeout_s)
        with self._condition:
            while True:
                frame = self._latest
                if frame is not None and (
                        after_sequence is None or self._sequence > after_sequence):
                    return dict(frame), self._sequence
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None, self._sequence
                self._condition.wait(remaining)


class RealSensePlugin:
    PREFIX = "camera"
    _INTRINSICS_WAIT_S = 2.0

    def __init__(self, plugin_config: dict, namespace: str, executor):
        cfg = plugin_config or {}
        self._namespace   = namespace
        self._color_topic = f"/{namespace}/camera/rgb"
        self._depth_topic = f"/{namespace}/camera/depth"
        self._dist_topic  = f"/{namespace}/camera/distance"
        self._body_mount_topic = f"/{namespace}/camera/depth/body_mount"
        self._align_depth = bool(cfg.get("align_depth_to_color", True))
        self._mount_cfg = dict(cfg.get("body_mount") or {})
        self._executor = executor
        self._proc = None
        self._meta_q = None
        self._meta_lock = threading.Lock()
        self._live_meta: dict | None = None
        self._frame_node = None
        self._ensure_frame_node()

    def _ensure_frame_node(self) -> None:
        """Create the cache subscription once for this plugin lifecycle."""
        if self._frame_node is not None:
            return
        node = _CameraFrameNode(self._color_topic)
        self._executor.add_node(node)
        self._frame_node = node

    def get_tools(self) -> list:
        return [self._color_tool(), self._depth_tool(), self._dist_tool()]

    def _color_tool(self) -> dict:
        return {
            "name": "camera_rgb",
            "type": "sensor",
            "multiInstance": False,
            "description": f"RealSense color camera — {RS_COLOR_W}x{RS_COLOR_H} JPEG @ {RS_COLOR_FPS}fps. Publishes CompressedImage to {self._color_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._color_topic, "format": "image/jpeg"}],
        }

    def _depth_tool(self) -> dict:
        return {
            "name": "camera_depth",
            "type": "sensor",
            "multiInstance": False,
            "description": f"RealSense depth camera — {RS_DEPTH_W}x{RS_DEPTH_H} 16UC1 zlib (mm) @ {RS_DEPTH_FPS}fps. Publishes to {self._depth_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._depth_topic, "format": "image/depth-zlib"}],
        }

    def _dist_tool(self) -> dict:
        return {
            "name": "camera_distance",
            "type": "sensor",
            "multiInstance": False,
            "description": f"RealSense center-point distance(m) + fps. Publishes at 10Hz to {self._dist_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._dist_topic, "format": "data/json"}],
        }

    def start(self) -> None:
        import multiprocessing as mp
        # A stopped plugin may be started again in the same driver process.
        # Recreate the cache node that stop() explicitly destroyed.
        self._ensure_frame_node()
        if self._proc is not None and self._proc.is_alive():
            return
        ctx = mp.get_context("spawn")
        self._meta_q = ctx.Queue(maxsize=4)
        with self._meta_lock:
            self._live_meta = None
        self._proc = ctx.Process(
            target=run_realsense_process,
            args=(self._namespace, self._meta_q, self._align_depth, self._mount_cfg),
            name="realsense", daemon=True,
        )
        self._proc.start()
        print(f"[bundle] RealSense capture forked → pid={self._proc.pid}")

    def _drain_meta(self, timeout_s: float = 0.0) -> dict | None:
        q = self._meta_q
        if q is not None:
            deadline = time.monotonic() + max(0.0, timeout_s)
            while True:
                try:
                    item = q.get_nowait()
                    if isinstance(item, dict):
                        with self._meta_lock:
                            self._live_meta = item
                except Exception:
                    with self._meta_lock:
                        has_meta = self._live_meta is not None
                    if has_meta or time.monotonic() >= deadline:
                        break
                    time.sleep(0.05)
        with self._meta_lock:
            return dict(self._live_meta) if self._live_meta is not None else None

    def _camera_info_for(self, tool_name: str) -> list[dict]:
        import camera_specs
        meta = self._drain_meta(0.0) or {}
        color_intr = (camera_specs.Intrinsics.from_dict(meta["color"])
                      if isinstance(meta.get("color"), dict) else None)
        depth_intr = (camera_specs.Intrinsics.from_dict(meta["depth"])
                      if isinstance(meta.get("depth"), dict) else None)
        registered = bool(meta.get("registered", self._align_depth))
        if tool_name == "camera_depth":
            intr = color_intr if (registered and color_intr is not None) else depth_intr
            return camera_specs.declare_depth(
                self._depth_topic,
                body_mount_topic=self._body_mount_topic,
                intrinsics=intr,
                registered_to_color=registered,
                mount_cfg=self._mount_cfg,
            )
        if tool_name == "camera_rgb":
            return camera_specs.declare_color(self._color_topic, color_intr)
        return []

    def stop(self) -> None:
        if self._proc is not None and self._proc.is_alive():
            self._proc.terminate()
            self._proc.join(timeout=3.0)
            if self._proc.is_alive():
                self._proc.kill()
                self._proc.join(timeout=2.0)
        self._proc = None
        node = self._frame_node
        self._frame_node = None
        if node is not None:
            try:
                self._executor.remove_node(node)
            except Exception as exc:
                print(f"[bundle] Could not remove RealSense cache node: {exc}",
                      flush=True)
            try:
                node.destroy_node()
            except Exception as exc:
                print(f"[bundle] Could not destroy RealSense cache node: {exc}",
                      flush=True)

    def is_running(self) -> bool:
        """Whether the one RealSense producer used by all camera cards is alive."""
        return self._proc is not None and self._proc.is_alive()

    def wait_for_color_frame(self, after_sequence=None, timeout_s=5.0):
        node = self._frame_node
        if node is None:
            return None, 0
        return node.wait_for_frame(after_sequence, timeout_s)

    def dispatch(self, action: str, args: dict) -> dict | None:
        tool_name = args.get('_tool_name', '')
        if action == "start":
            if self._live_meta is None:
                self._drain_meta(timeout_s=self._INTRINSICS_WAIT_S)
            reply = {"state": "running"}
            if tool_name in ("camera_rgb", "camera_depth"):
                reply["camera_info"] = self._camera_info_for(tool_name)
            return reply
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            if tool_name == 'camera_depth':
                return {
                    "state": "running",
                    "topic_out": [{"topic": self._depth_topic, "format": "image/depth-zlib"}],
                    "camera_info": self._camera_info_for("camera_depth"),
                }
            if tool_name == 'camera_distance':
                return {"state": "running", "topic_out": [{"topic": self._dist_topic, "format": "data/json"}]}
            return {
                "state": "running",
                "topic_out": [{"topic": self._color_topic, "format": "image/jpeg"}],
                "camera_info": self._camera_info_for("camera_rgb"),
            }
        return None


def run_realsense_process(namespace: str, meta_q=None, align_depth: bool = True,
                          mount_cfg: dict | None = None) -> None:
    """RealSense subprocess entry — independent GIL for full 1080p@15fps throughput.

    All heavy imports (cv2, numpy, pyrealsense2, sensor_msgs) happen here
    so the main process is not affected if these packages are missing.
    """
    # ``spawn`` starts a fresh interpreter, so the parent process's atomic
    # Docker-log writer is not inherited.  Install it before heavy imports,
    # ROS/native initialization, or any child-process output.
    from common import logsafe
    logsafe.install(check_fd=False)

    import os
    import cv2
    import numpy as np
    import pyrealsense2 as rs
    import rclpy
    from rclpy.node import Node as _Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from std_msgs.msg import String as _String
    from sensor_msgs.msg import Image, CompressedImage

    _QOS = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.VOLATILE,
    )

    class _RealSenseNode(_Node):
        def __init__(self, color_topic, depth_topic, dist_topic,
                     mount_topic, align_depth=True, mount_cfg=None):
            super().__init__("g1_realsense")
            self._color_pub = self.create_publisher(CompressedImage, color_topic, _QOS)
            from sensor_msgs.msg import CompressedImage as _CI
            self._depth_pub = self.create_publisher(_CI, depth_topic, _QOS)
            self._dist_pub  = self.create_publisher(_String, dist_topic, _QOS)
            self._mount_pub = self.create_publisher(_String, mount_topic, _QOS)
            self._mount_topic = mount_topic
            self._align_depth = bool(align_depth)
            self._align = rs.align(rs.stream.color) if self._align_depth else None
            self._mount_cfg = dict(mount_cfg or {})
            self._last_mount_pub = 0.0

            self._pipeline = None
            self._last_ts        = 0.0
            self._last_dist_time = 0.0

            self._depth_q = queue.Queue(maxsize=1)
            self._depth_worker = None

            self._color_q = queue.Queue(maxsize=1)
            self._color_worker = None
            self._capture_worker = None

            self._worker_stop = threading.Event()
            self._depth_err_log = _ErrorLogThrottle(every=100)
            self._color_err_log = _ErrorLogThrottle(every=100)
            self._frame_err_log = _ErrorLogThrottle(every=100)
            self._capture_err_log = _ErrorLogThrottle(every=20)
            self._reconnect_err_log = _ErrorLogThrottle(every=20)
            self._nodev_err_log = _ErrorLogThrottle(every=20)

            self.get_logger().info(
                f"RealSenseNode ready — color:{color_topic} depth:{depth_topic} dist:{dist_topic}"
            )

        def _open_pipeline(self, *, hw_reset: bool = False):
            ctx = rs.context()
            devs = ctx.query_devices()
            if len(devs) == 0:
                should_log, n = self._nodev_err_log.record_error()
                if should_log:
                    self.get_logger().warn(f"RealSenseNode: no device connected (n={n})")
                return None
            self._nodev_err_log.record_success()
            if hw_reset:
                try:
                    self.get_logger().warn("[realsense] issuing hardware_reset() to recover stream")
                    devs[0].hardware_reset()
                except Exception as exc:
                    self.get_logger().warn(f"[realsense] hardware_reset failed: {exc}")
                time.sleep(4.0)
                ctx = rs.context()
                devs = ctx.query_devices()
                if len(devs) == 0:
                    return None
            serial = devs[0].get_info(rs.camera_info.serial_number)

            pipeline = rs.pipeline()
            config = rs.config()
            config.enable_device(serial)
            config.enable_stream(rs.stream.depth, RS_DEPTH_W, RS_DEPTH_H, rs.format.z16, RS_DEPTH_FPS)
            config.enable_stream(rs.stream.color, RS_COLOR_W, RS_COLOR_H, rs.format.bgr8, RS_COLOR_FPS)

            # Use wait_for_frames() polling loop rather than callback mode:
            # calling rs.align.process() inside a librealsense callback deadlocks the syncer.
            profile = pipeline.start(config)
            self._pipeline = pipeline
            try:
                import camera_specs
                c_intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
                d_intr = profile.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
                color_spec = camera_specs.Intrinsics.from_realsense(
                    c_intr, frame_id=camera_specs.COLOR_OPTICAL_FRAME, serial=serial)
                depth_spec = camera_specs.Intrinsics.from_realsense(
                    d_intr, frame_id=camera_specs.DEPTH_OPTICAL_FRAME, serial=serial)
                if meta_q is not None:
                    try:
                        while not meta_q.empty():
                            meta_q.get_nowait()
                    except Exception:
                        pass
                    try:
                        meta_q.put_nowait({
                            "color": color_spec.to_dict(),
                            "depth": depth_spec.to_dict(),
                            "registered": self._align_depth,
                        })
                    except Exception:
                        pass
                self.get_logger().info(
                    f"RealSense intrinsics ready — color {color_spec.width}x{color_spec.height} "
                    f"fx={color_spec.fx:.1f} fy={color_spec.fy:.1f} align={self._align_depth}"
                )
            except Exception as exc:
                self.get_logger().warn(f"RealSense intrinsics read failed: {exc}")
            self.get_logger().info(f"RealSense capture started — device {serial}")
            return pipeline

        def start_capture(self):
            if self._pipeline is not None:
                return
            self._worker_stop.clear()
            self._depth_worker = threading.Thread(target=self._depth_loop, name="rs_depth", daemon=True)
            self._depth_worker.start()
            self._color_worker = threading.Thread(target=self._color_loop, name="rs_color", daemon=True)
            self._color_worker.start()

            try:
                self._open_pipeline(hw_reset=False)
            except Exception as exc:
                self.get_logger().warn(f"[realsense] initial open failed ({exc}), retrying with hardware_reset")
                try:
                    self._open_pipeline(hw_reset=True)
                except Exception as exc2:
                    self.get_logger().warn(f"[realsense] hardware_reset open failed ({exc2}); capture loop will keep retrying")
            self._capture_worker = threading.Thread(target=self._capture_loop, name="rs_capture", daemon=True)
            self._capture_worker.start()

        def stop_capture(self):
            self._worker_stop.set()
            if self._capture_worker is not None:
                self._capture_worker.join(timeout=3.0)
                self._capture_worker = None
            if self._pipeline is not None:
                try:
                    self._pipeline.stop()
                except Exception:
                    pass
                self._pipeline = None
            if self._depth_worker is not None:
                self._depth_worker.join(timeout=2.0)
                self._depth_worker = None
            if self._color_worker is not None:
                self._color_worker.join(timeout=2.0)
                self._color_worker = None
            self.get_logger().info("RealSense capture stopped")

        def _reconnect_pipeline(self, *, hw_reset: bool = False):
            old = self._pipeline
            self._pipeline = None
            if old is not None:
                try:
                    old.stop()
                except Exception:
                    pass
            time.sleep(1.0)
            if self._worker_stop.is_set():
                return
            try:
                if self._open_pipeline(hw_reset=hw_reset) is not None:
                    self._reconnect_err_log.record_success()
            except Exception as exc:
                should_log, n = self._reconnect_err_log.record_error()
                if should_log:
                    self.get_logger().warn(f"[realsense] reconnect failed (n={n}): {exc}")
                time.sleep(2.0)

        def _capture_loop(self):
            consec_timeouts = 0
            while not self._worker_stop.is_set():
                pipe = self._pipeline
                if pipe is None:
                    self._reconnect_pipeline(hw_reset=False)
                    continue
                try:
                    fs = pipe.wait_for_frames(timeout_ms=2000)
                except RuntimeError as exc:
                    if self._worker_stop.is_set():
                        break
                    msg = str(exc)
                    consec_timeouts += 1
                    should_log, n = self._capture_err_log.record_error()
                    if should_log:
                        self.get_logger().warn(
                            f"[realsense] wait_for_frames error (n={n}, consec={consec_timeouts}): {msg}"
                        )
                    fatal = ("disconnected" in msg.lower() or "before start" in msg.lower())
                    if fatal or consec_timeouts >= 3:
                        consec_timeouts = 0
                        self._reconnect_pipeline(hw_reset=(not fatal))
                    else:
                        time.sleep(0.2)
                    continue
                except Exception as exc:
                    if not self._worker_stop.is_set():
                        should_log, n = self._capture_err_log.record_error()
                        if should_log:
                            self.get_logger().error(f"[realsense] capture error (n={n}): {exc}")
                    time.sleep(0.5)
                    continue
                consec_timeouts = 0
                self._capture_err_log.record_success()
                self._on_frame(fs)

        def _depth_loop(self):
            while not self._worker_stop.is_set():
                try:
                    depth_np, stamp = self._depth_q.get(timeout=0.5)
                except queue.Empty:
                    continue
                try:
                    # zlib 压缩，不发原始 z16：640x480 的原始帧是 ~614 KB，DDS 序列化在 ARM64 上会打满 CPU，压缩后 ~10-15 KB。转换与 agibot/A3 的 _to_zlib 同形。
                    import zlib as _zlib
                    from sensor_msgs.msg import CompressedImage as _CI
                    if depth_np.shape != (RS_DEPTH_H, RS_DEPTH_W):
                        depth_np = cv2.resize(
                            depth_np, (RS_DEPTH_W, RS_DEPTH_H),
                            interpolation=cv2.INTER_NEAREST,
                        )
                    msg = _CI()
                    msg.header.stamp = stamp
                    msg.header.frame_id = (
                        "camera_color_optical_frame" if self._align_depth
                        else "camera_depth_optical_frame"
                    )
                    msg.format = "16UC1; compressedDepth zlib"
                    # The size is the format's contract (640x480 little-endian
                    # uint16 mm), not a field on the wire.
                    msg.data = _zlib.compress(
                        depth_np.astype("<u2", copy=False).tobytes(), 1)
                    self._depth_pub.publish(msg)
                    now_m = time.monotonic()
                    if now_m - self._last_mount_pub >= 1.0:
                        self._last_mount_pub = now_m
                        import camera_specs
                        mount_msg = _String()
                        mount_msg.data = json.dumps(camera_specs.build_static_body_mount(
                            topic=self._mount_topic,
                            child_frame=msg.header.frame_id,
                            mount_cfg=self._mount_cfg,
                        ))
                        self._mount_pub.publish(mount_msg)
                    self._depth_err_log.record_success()
                except Exception as e:
                    should_log, n = self._depth_err_log.record_error()
                    if should_log:
                        self.get_logger().error(f"[realsense] depth publish error (n={n}): {e}")

        def _color_loop(self):
            while not self._worker_stop.is_set():
                try:
                    color_np, stamp = self._color_q.get(timeout=0.5)
                except queue.Empty:
                    continue
                try:
                    ok, jpg = cv2.imencode(".jpg", color_np, [cv2.IMWRITE_JPEG_QUALITY, RS_JPEG_QUALITY])
                    if ok:
                        cmsg = CompressedImage()
                        cmsg.header.stamp = stamp
                        cmsg.header.frame_id = "camera_color_optical_frame"
                        cmsg.format = "jpeg"
                        cmsg.data = jpg.tobytes()
                        self._color_pub.publish(cmsg)
                    self._color_err_log.record_success()
                except Exception as e:
                    should_log, n = self._color_err_log.record_error()
                    if should_log:
                        self.get_logger().error(f"[realsense] color publish error (n={n}): {e}")

        def _on_frame(self, frame):
            try:
                if not frame.is_frameset():
                    return
                fs = frame.as_frameset()
                if self._align is not None:
                    fs = self._align.process(fs)
                color_frame = fs.get_color_frame()
                depth_frame = fs.get_depth_frame()
                stamp = self.get_clock().now().to_msg()

                if color_frame:
                    color_np = np.array(color_frame.get_data(), copy=True)
                    try:
                        self._color_q.get_nowait()
                    except queue.Empty:
                        pass
                    self._color_q.put((color_np, stamp))

                dist = 0.0
                if depth_frame:
                    dist = depth_frame.get_distance(
                        depth_frame.get_width() // 2,
                        depth_frame.get_height() // 2,
                    )
                    depth_np = np.array(depth_frame.get_data())
                    try:
                        self._depth_q.get_nowait()
                    except queue.Empty:
                        pass
                    self._depth_q.put((depth_np, stamp))

                now = time.monotonic()
                if now - self._last_dist_time >= RS_DIST_INTERVAL:
                    fps = 1.0 / (now - self._last_ts) if self._last_ts > 0 else 0.0
                    self._last_dist_time = now
                    self._last_ts = now
                    out = _String()
                    out.data = json.dumps({"distance_m": round(dist, 3), "fps": round(fps, 1)})
                    self._dist_pub.publish(out)
                else:
                    self._last_ts = now
                self._frame_err_log.record_success()
            except Exception as e:
                should_log, n = self._frame_err_log.record_error()
                if should_log:
                    self.get_logger().error(f"[realsense] frame error (n={n}): {e}")

    color_topic = f"/{namespace}/camera/rgb"
    depth_topic = f"/{namespace}/camera/depth"
    dist_topic  = f"/{namespace}/camera/distance"
    mount_topic = f"/{namespace}/camera/depth/body_mount"

    rclpy.init()
    node = _RealSenseNode(
        color_topic, depth_topic, dist_topic, mount_topic,
        align_depth=align_depth, mount_cfg=mount_cfg,
    )
    node.start_capture()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    print(f"[realsense-proc] started — {color_topic} (pid={os.getpid()})", flush=True)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    except Exception as e:
        # SIGTERM shuts rclpy down asynchronously. Its executor reports that
        # expected exit as ExternalShutdownException on Humble.
        if rclpy.ok():
            print(f"[realsense-proc] executor stopped: {e}", flush=True)
    finally:
        node.stop_capture()
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass
        print("[realsense-proc] stopped", flush=True)


# ── VisionCapturePlugin (persistent RGB photos and videos) ──────────────────

_VISION_FIRST_FRAME_TIMEOUT_S = 5.0
_VISION_MAX_FRAME_AGE_S = 3.0


def _vision_acp_notify(action_id, status, result):
    """Report an asynchronous terminal result using Agent Core's ACP API."""
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    payload = json.dumps({
        "action_id": action_id, "status": status, "result": result,
        "tool": "vision_capture", "ts": time.time(),
    }).encode()
    request = urllib.request.Request(
        url + "/api/acp/complete", data=payload,
        headers={"Content-Type": "application/json"}, method="POST")
    context = ssl.create_default_context()
    if url.startswith(("https://localhost:", "https://127.0.0.1:")):
        context.check_hostname = False
        context.verify_mode = ssl.CERT_NONE
    try:
        with urllib.request.urlopen(request, timeout=3, context=context):
            pass
    except Exception as exc:
        print(f"[vision_capture] ACP callback failed: {exc}", flush=True)


class VisionCapturePlugin:
    """Persist media while sharing the camera_rgb RealSense producer."""

    PREFIX = "vision_capture"

    def __init__(self, plugin_config, namespace, executor, camera_plugin=None):
        self._executor = executor
        self._audio_topic = f"/{namespace}/mic/audio"
        self._camera = camera_plugin
        self._output_dir = Path(str(plugin_config.get(
            "output_dir", "/opt/phanthy-motus/data/vision_capture"))).expanduser()
        self._fps = max(1, min(15, int(plugin_config.get("fps", 15))))
        self._max_duration_s = max(
            1, min(30, int(plugin_config.get("max_duration_s", 30))))
        self._recording_lock = threading.Lock()
        self._active_recording = None
        self._last_recording = None

    def get_tool(self):
        return {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": (
                "Manage saved G1 media, capture an RGB photo or record an H.264 MP4 video "
                "with microphone AAC audio by default. "
                "(1–30 seconds) to persistent storage. Capture requires the camera "
                "card to remain enabled (plugins.camera.enabled=true)."),
            "inputSchema": {"type": "object", "properties": {
                "action": {"type": "string", "enum": [
                    "start", "capture_photo", "record_video", "start_recording", "stop_recording", "list", "delete", "info", "stop"]},
                "duration": {"type": "number", "minimum": 1,
                             "maximum": self._max_duration_s,
                             "description": "定时录像秒数，默认 5，最大 30。"},
                "duration_s": {"type": "integer", "minimum": 1,
                               "maximum": self._max_duration_s,
                               "description": "兼容旧接口；优先使用 duration。"},
                "image_name": {"type": "string", "description": "照片名称，可省略；英文、数字、点、下划线、短横线，自动补 .jpg。"},
                "video_name": {"type": "string", "description": "录像名称，可省略；英文、数字、点、下划线、短横线，自动补 .mp4。"},
                "include_audio": {
                    "type": "boolean", "default": True,
                    "title": "兼容音频选项",
                    "description": (
                        "默认有声；旧调用可显式传 false 录制无声。使用 Camera/Mic ROS 发布端时间戳"
                        "对齐 VFR 视频与 AAC 音轨；不是硬件级同步。需启用 mic；"
                        "无音频、长时间断音或只有零 PCM 时明确失败，不降级为无声录像。"),
                },
                "media_type": {
                    "type": "string", "enum": ["all", "photo", "video"], "default": "all",
                    "description": "list 可选 all/photo/video；delete 必须选择 photo 或 video。",
                },
                "filename": {
                    "type": "string", "description": "删除的完整文件名，含 .jpg 或 .mp4；不接受路径。",
                },
                "limit": {
                    "type": "integer", "minimum": 1, "maximum": 200, "default": 50,
                    "description": "list 返回的最大文件数，按修改时间从新到旧排列。",
                },
            }, "required": ["action"], "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "检查 RGB 相机是否就绪。"},
                    "capture_photo": {"params": ["image_name"], "description": "拍照并保存 JPG；不填名称则自动生成。"},
                    "record_video": {"params": ["video_name", "duration"],
                                     "description": "定时录制有声 MP4，默认 5 秒、最大 30 秒。"},
                    "start_recording": {"params": ["video_name"], "description": "开始有声录像并立即返回，最长 30 秒后自动保存。"},
                    "stop_recording": {"params": [], "description": "结束当前录像并保存；编码完成后异步返回文件。"},
                    "list": {"params": ["media_type", "limit"], "description": "列出已保存的照片和视频，不含临时或生成中的文件。"},
                    "delete": {"params": ["media_type", "filename"], "description": "删除指定媒体文件；录制或编码期间不能删除视频。"},
                    "info": {"params": [], "description": "查看保存目录与相机状态。"},
                    "stop": {"params": [], "description": "取消录像并删除未完成文件。"},
                },
                "x-completion": {"actions": ["record_video", "stop_recording"],
                                 "timeout": self._max_duration_s + 45}},
        }

    @staticmethod
    def _valid_media_name(filename, media_type):
        import re
        extension = "jpg" if media_type == "photo" else "mp4"
        return (isinstance(filename, str) and re.fullmatch(
            r"[A-Za-z0-9][A-Za-z0-9._-]{0,199}\." + extension,
            filename, re.IGNORECASE) is not None)

    def _open_media_directory(self, media_type, create=False):
        """Pin each directory with no-follow opens, including all ancestors.

        A checked Path.resolve() followed by unlink() would permit a directory
        symlink swap between validation and deletion. Relative fd operations
        keep access in the directory actually opened, without following links.
        """
        directory = self._output_dir.absolute() / (
            "photos" if media_type == "photo" else "videos")
        if ".." in directory.parts:
            raise ValueError("Media output directory must not contain '..'")
        flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_CLOEXEC
        fd = os.open("/", flags)
        try:
            for component in directory.parts[1:]:
                try:
                    next_fd = os.open(component, flags, dir_fd=fd)
                except FileNotFoundError:
                    if not create:
                        raise
                    try:
                        os.mkdir(component, 0o755, dir_fd=fd)
                    except FileExistsError:
                        pass
                    next_fd = os.open(component, flags, dir_fd=fd)
                os.close(fd)
                fd = next_fd
            return fd
        except Exception:
            os.close(fd)
            raise

    @staticmethod
    def _media_error(exc):
        import errno
        if isinstance(exc, FileNotFoundError):
            code = "FILE_NOT_FOUND"
        elif isinstance(exc, PermissionError):
            code = "PERMISSION_DENIED"
        elif isinstance(exc, ValueError):
            code = "INVALID_PATH"
        elif getattr(exc, "errno", None) in (errno.ELOOP, errno.ENOTDIR):
            code = "UNSAFE_PATH"
        else:
            code = "FILE_OPERATION_FAILED"
        return {"ok": False, "code": code, "message": str(exc)}

    def _iter_media(self, media_types):
        import stat
        for media_type in media_types:
            try:
                fd = self._open_media_directory(media_type)
            except FileNotFoundError:
                continue
            try:
                for filename in os.listdir(fd):
                    if not self._valid_media_name(filename, media_type):
                        continue
                    try:
                        info = os.stat(filename, dir_fd=fd, follow_symlinks=False)
                    except FileNotFoundError:
                        continue  # An external process removed it meanwhile.
                    if not stat.S_ISREG(info.st_mode) or info.st_size == 0:
                        continue
                    path = self._output_dir / (
                        "photos" if media_type == "photo" else "videos") / filename
                    active = self._active_recording
                    if (active and not active.get("finished") and active.get("path")
                            and os.path.abspath(path) == os.path.abspath(active["path"])):
                        continue
                    yield {"filename": filename, "media_type": media_type,
                           "size": info.st_size,
                           "modified_at": datetime.fromtimestamp(
                               info.st_mtime).astimezone().isoformat(timespec="seconds"),
                           "file_path": str(path.absolute()),
                           "mime": "image/jpeg" if media_type == "photo" else "video/mp4",
                           "_mtime_ns": info.st_mtime_ns}
            finally:
                os.close(fd)

    def _list_media(self, args):
        import heapq
        media_type = args.get("media_type", "all")
        limit = args.get("limit", 50)
        if media_type not in ("all", "photo", "video"):
            return {"ok": False, "code": "INVALID_MEDIA_TYPE",
                    "message": "media_type must be all, photo or video"}
        if type(limit) is not int or not 1 <= limit <= 200:
            return {"ok": False, "code": "INVALID_LIMIT",
                    "message": "limit must be an integer between 1 and 200"}
        types = ("photo", "video") if media_type == "all" else (media_type,)
        try:
            with self._recording_lock:
                files = heapq.nlargest(limit + 1, self._iter_media(types),
                                      key=lambda item: (item["_mtime_ns"], item["filename"]))
            truncated = len(files) > limit
            files = files[:limit]
            for item in files:
                item.pop("_mtime_ns")
            return {"ok": True, "files": files, "count": len(files),
                    "limit": limit, "truncated": truncated}
        except (OSError, ValueError) as exc:
            return self._media_error(exc)

    def _delete_media(self, args):
        import stat
        media_type = args.get("media_type")
        filename = args.get("filename")
        if media_type not in ("photo", "video"):
            return {"ok": False, "code": "INVALID_MEDIA_TYPE",
                    "message": "delete requires media_type photo or video"}
        if not self._valid_media_name(filename, media_type):
            return {"ok": False, "code": "INVALID_FILENAME",
                    "message": "filename must be a plain .jpg photo or .mp4 video filename"}
        try:
            with self._recording_lock:
                # Be conservative even before the worker has reserved its path.
                if media_type == "video" and self._active_recording:
                    return {"ok": False, "code": "MEDIA_BUSY",
                            "message": "Cannot delete videos while recording or encoding"}
                fd = self._open_media_directory(media_type)
                try:
                    info = os.stat(filename, dir_fd=fd, follow_symlinks=False)
                    if stat.S_ISLNK(info.st_mode):
                        return {"ok": False, "code": "UNSAFE_PATH",
                                "message": "Symbolic links cannot be deleted by this card"}
                    if not stat.S_ISREG(info.st_mode):
                        return {"ok": False, "code": "NOT_A_FILE",
                                "message": "Only regular media files can be deleted"}
                    os.unlink(filename, dir_fd=fd)
                finally:
                    os.close(fd)
            return {"ok": True, "state": "deleted", "media_type": media_type,
                    "filename": filename}
        except (OSError, ValueError) as exc:
            return self._media_error(exc)

    def _camera_ready(self):
        return self._camera is not None and self._camera.is_running()

    @staticmethod
    def _precondition_error():
        return {"ok": False, "code": "PRECONDITION_FAILED",
                "message": ("vision_capture requires the camera card; set "
                            "plugins.camera.enabled=true")}

    def _frame(self, after_sequence=None,
               timeout_s=_VISION_FIRST_FRAME_TIMEOUT_S):
        if not self._camera_ready():
            raise RuntimeError("G1 camera_rgb worker is unavailable")
        frame, sequence = self._camera.wait_for_color_frame(
            after_sequence, timeout_s)
        if not isinstance(frame, dict) or not frame.get("data"):
            raise RuntimeError("No RGB frame has arrived yet")
        age = time.monotonic() - frame["received_monotonic"]
        if age > _VISION_MAX_FRAME_AGE_S:
            frame, sequence = self._camera.wait_for_color_frame(sequence, timeout_s)
            if (not isinstance(frame, dict) or not frame.get("data")
                    or time.monotonic() - frame["received_monotonic"]
                    > _VISION_MAX_FRAME_AGE_S):
                raise RuntimeError("No fresh RGB frame has arrived yet")
        return frame, sequence

    def _info(self):
        frame = None
        if self._camera_ready():
            try:
                frame, _ = self._frame(timeout_s=0)
            except RuntimeError:
                pass
        age = (time.monotonic() - frame["received_monotonic"]
               if frame else None)
        with self._recording_lock:
            active = ({key: self._active_recording.get(key) for key in (
                "action_id", "state", "duration_s", "include_audio", "manual", "started_at", "path")}
                if self._active_recording else None)
            last = self._last_recording
        ready = self._camera_ready() and age is not None
        result = {
            "ok": ready, "state": "ready" if ready else "waiting_for_camera",
            "source": "g1_camera_rgb", "topic": self._camera._color_topic
            if self._camera else None,
            "output_dir": str(self._output_dir),
            "photos_dir": str(self._output_dir / "photos"),
            "videos_dir": str(self._output_dir / "videos"),
            "fps": self._fps, "max_duration_s": self._max_duration_s,
            "latest_frame_age_s": round(age, 3) if age is not None else None,
            "encoder_available": shutil.which("ffmpeg") is not None,
            "active_recording": active, "last_recording": last,
        }
        if self._camera is None:
            result.update(self._precondition_error())
            result["state"] = "error"
        return result

    def start(self):
        if self._camera is None:
            return {"state": "error", **self._precondition_error()}
        return {"state": "ready" if self._camera_ready() else "error"}

    def _media_filename(self, value, media_type):
        import re
        extension = ".jpg" if media_type == "photo" else ".mp4"
        if value is None or value == "":
            prefix = "IMG" if media_type == "photo" else "VID"
            return prefix + "_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f") + extension
        if not isinstance(value, str):
            raise ValueError("Media name must be a string")
        stem = value.strip()
        if stem.lower().endswith(extension):
            stem = stem[:-len(extension)]
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,99}", stem):
            raise ValueError("Media name must be 1-100 ASCII letters, digits, '.', '_' or '-'; no paths")
        return stem + extension

    def _reserve_media_file(self, media_type, filename):
        fd = self._open_media_directory(media_type, create=True)
        try:
            output_fd = os.open(filename, os.O_WRONLY | os.O_CREAT | os.O_EXCL |
                                os.O_NOFOLLOW | os.O_CLOEXEC, 0o644, dir_fd=fd)
        finally:
            os.close(fd)
        path = self._output_dir.absolute() / ("photos" if media_type == "photo" else "videos") / filename
        try:
            return path, os.fdopen(output_fd, "wb")
        except Exception:
            os.close(output_fd)
            self._remove_partial(path)
            raise

    def _media_result(self, path, media_type, state):
        path = Path(path)
        override = os.environ.get("PHANTHY_CHANNEL_OUTPUT_DIR")
        try:
            channel_path = Path("/work/resource") / path.relative_to(Path("/opt/phanthy-motus/data"))
        except ValueError:
            channel_path = path
        if override:
            channel_path = Path(override) / path.relative_to(self._output_dir.absolute())
        return {"ok": True, "state": state, "media_type": media_type,
                "filename": path.name, "file_path": str(path), "path": str(path),
                "channel_reply_path": str(channel_path),
                "mime": "image/jpeg" if media_type == "photo" else "video/mp4",
                "size": path.stat().st_size}

    def _capture_photo(self, args=None):
        if self._camera is None:
            return self._precondition_error()
        path = None
        try:
            filename = self._media_filename((args or {}).get("image_name"), "photo")
        except ValueError as exc:
            return {"ok": False, "code": "INVALID_FILENAME", "message": str(exc)}
        try:
            frame, _ = self._frame()
            with self._recording_lock:
                path, output = self._reserve_media_file("photo", filename)
                try:
                    with output:
                        output.write(frame["data"])
                    return {**self._media_result(path, "photo", "captured"),
                            "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                            "frame_age_s": round(time.monotonic() - frame["received_monotonic"], 3)}
                except Exception:
                    self._remove_partial(path)
                    path = None
                    raise
        except FileExistsError:
            return {"ok": False, "code": "FILE_EXISTS", "message": "File already exists: " + filename}
        except Exception as exc:
            return {"ok": False, "code": "CAPTURE_FAILED", "message": str(exc)}

    @staticmethod
    def _remove_partial(path):
        try:
            path.unlink(missing_ok=True)
        except OSError as exc:
            print(f"[vision_capture] could not remove partial file {path}: {exc}",
                  flush=True)
            return str(exc)
        return None

    @staticmethod
    def _write_video_frame(process, data, cancel_event):
        pending = memoryview(data)
        deadline = time.monotonic() + 5.0
        while pending:
            if cancel_event.is_set():
                return False
            if process.poll() is not None:
                raise RuntimeError("ffmpeg exited while encoding")
            if time.monotonic() >= deadline:
                raise RuntimeError("ffmpeg input timed out")
            if not select.select([], [process.stdin], [], 0.1)[1]:
                continue
            try:
                pending = pending[os.write(process.stdin.fileno(), pending):]
            except BlockingIOError:
                pass
        return True

    @staticmethod
    def _terminate_encoder(process):
        if process is None:
            return
        try:
            if process.stdin and not process.stdin.closed:
                process.stdin.close()
        except Exception:
            pass
        try:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=2)
        except Exception:
            try:
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=2)
            except Exception:
                pass

    def _record_video(self, active):
        if active.get("include_audio", False) or active.get("manual", False):
            from av_recording import record_av
            return record_av(self, active)
        process = None
        path = None
        completed = False
        cancel = active["cancel_event"]
        try:
            _, sequence = self._frame()
            if cancel.is_set():
                raise RuntimeError("Video recording was cancelled")
            directory = self._output_dir / "videos"
            directory.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            if active.get("reserved_path"):
                path = Path(active["reserved_path"])
            else:
                path = directory / f"video_{stamp}.mp4"
                with path.open("xb"):
                    pass
            with self._recording_lock:
                active["path"] = str(path)
            with tempfile.TemporaryFile() as errors:
                process = subprocess.Popen([
                    "ffmpeg", "-nostdin", "-y", "-loglevel", "error",
                    "-f", "mjpeg", "-r", str(self._fps), "-i", "-", "-an",
                    "-c:v", "libx264", "-preset", "ultrafast",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path),
                ], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                    stderr=errors, bufsize=0)
                os.set_blocking(process.stdin.fileno(), False)
                with self._recording_lock:
                    active["process"] = process
                frames = 0
                deadline = time.monotonic() + active["duration_s"]
                while (time.monotonic() < deadline and not cancel.is_set()
                       and not active.get("save_event", threading.Event()).is_set()):
                    tick = time.monotonic()
                    frame, sequence = self._frame(
                        sequence, max(0.25, 2.0 / self._fps))
                    if not self._write_video_frame(process, frame["data"], cancel):
                        break
                    frames += 1
                    cancel.wait(min(
                        max(0.0, 1.0 / self._fps - (time.monotonic() - tick)),
                        max(0.0, deadline - time.monotonic())))
                if cancel.is_set():
                    raise RuntimeError("Video recording was cancelled")
                process.stdin.close()
                if process.wait(timeout=10) != 0 or not frames or not path.stat().st_size:
                    errors.seek(0)
                    message = errors.read(4096).decode("utf-8", "replace")
                    raise RuntimeError(message.strip() or "ffmpeg failed to create MP4")
            completed = True
            actual = min(active["duration_s"], frames / self._fps)
            return {
                "ok": True, "media_type": "video", "file_path": str(path),
                "recorded_duration_s": actual, "frames": frames, "include_audio": False,
                "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
            }
        except Exception as exc:
            return {"ok": False,
                    "code": "RECORD_CANCELLED" if cancel.is_set() else "RECORD_FAILED",
                    "message": str(exc)}
        finally:
            self._terminate_encoder(process)
            with self._recording_lock:
                active["process"] = None
            if not completed and path is not None:
                self._remove_partial(path)

    def _record_video_async(self, active):
        try:
            result = self._record_video(active)
        except Exception as exc:
            result = {"ok": False, "code": "RECORD_FAILED", "message": str(exc)}
        with self._recording_lock:
            cleanup_error = None
            if active["cancel_event"].is_set():
                if result.get("ok"):
                    cleanup_error = self._remove_partial(Path(result["file_path"]))
                result = {"ok": False, "code": "RECORD_CANCELLED", "message": "Video recording was cancelled"}
            if result.get("ok"):
                try:
                    result.update(self._media_result(result["file_path"], "video", "recorded"))
                except Exception as exc:
                    result = {"ok": False, "code": "FILE_OPERATION_FAILED", "message": str(exc)}
            if not result.get("ok") and active.get("reserved_path"):
                cleanup_error = self._remove_partial(Path(active["reserved_path"])) or cleanup_error
            if cleanup_error:
                result["cleanup_error"] = cleanup_error
            status = ("completed" if result.get("ok") else
                      "cancelled" if result.get("code") == "RECORD_CANCELLED" else "error")
            self._last_recording = {"action_id": active["action_id"], "status": status, "result": result}
            active["state"] = status
            active["finished"] = True
            notifications = [active["action_id"]]
            if active.get("stop_action_id"):
                notifications.append(active["stop_action_id"])
        try:
            for action_id in notifications:
                _vision_acp_notify(action_id, status, result)
        finally:
            with self._recording_lock:
                if self._active_recording is active:
                    self._active_recording = None

    def _start_video_recording(self, args, manual=False):
        import math
        requested = self._max_duration_s if manual else args.get("duration", args.get("duration_s", min(5, self._max_duration_s)))
        if (isinstance(requested, bool) or not isinstance(requested, (int, float))
                or not math.isfinite(requested) or not 1 <= requested <= self._max_duration_s):
            return {"ok": False, "code": "INVALID_DURATION",
                    "message": f"duration must be between 1 and {self._max_duration_s} seconds"}
        if "duration" not in args and not manual and "duration_s" in args and type(requested) is not int:
            return {"ok": False, "code": "INVALID_DURATION", "message": "Legacy duration_s must be an integer"}
        include_audio = args.get("include_audio", True)
        if type(include_audio) is not bool:
            return {"ok": False, "code": "INVALID_AUDIO_OPTION", "message": "include_audio must be a boolean"}
        if self._camera is None:
            return self._precondition_error()
        try:
            filename = self._media_filename(args.get("video_name"), "video")
        except ValueError as exc:
            return {"ok": False, "code": "INVALID_FILENAME", "message": str(exc)}
        if not self._camera_ready():
            return {"ok": False, "code": "RECORD_FAILED", "message": "G1 camera_rgb worker is unavailable"}
        if shutil.which("ffmpeg") is None:
            return {"ok": False, "code": "RECORD_FAILED", "message": "ffmpeg is required"}
        with self._recording_lock:
            if self._active_recording:
                return {"ok": False, "code": "RECORD_IN_PROGRESS", "message": "A recording or encoding is already in progress",
                        "action_id": self._active_recording["action_id"]}
            try:
                path, reservation = self._reserve_media_file("video", filename)
                reservation.close()
            except FileExistsError:
                return {"ok": False, "code": "FILE_EXISTS", "message": "File already exists: " + filename}
            except (OSError, ValueError) as exc:
                return self._media_error(exc)
            action_id = f"vision_capture_record_video_{uuid4().hex}"
            active = {"action_id": action_id, "state": "recording", "duration_s": requested,
                      "manual": manual, "include_audio": include_audio,
                      "started_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                      "cancel_event": threading.Event(), "save_event": threading.Event(),
                      "process": None, "path": str(path), "reserved_path": str(path), "finished": False}
            thread = threading.Thread(target=self._record_video_async, args=(active,), daemon=True,
                                      name="g1_vision_capture_record_video")
            active["thread"] = thread
            self._active_recording = active
            try:
                thread.start()
            except Exception as exc:
                self._active_recording = None
                self._remove_partial(path)
                return {"ok": False, "code": "RECORD_FAILED", "message": str(exc)}
        result = {"ok": True, "state": "recording" if manual else "queued",
                  "media_type": "video", "filename": filename, "file_path": str(path), "path": str(path),
                  "mime": "video/mp4", "include_audio": include_audio,
                  "requested_duration_s": requested, "max_duration_s": self._max_duration_s}
        # Manual start is a completed control operation, not a pending action
        # barrier: stop_recording must remain callable while capture is active.
        result["recording_id" if manual else "action_id"] = action_id
        return result

    def _stop_recording(self):
        with self._recording_lock:
            active = self._active_recording
            if not active:
                return {"ok": True, "state": "idle", "message": "No active recording"}
            if active.get("finished"):
                return self._last_recording["result"]
            if active["cancel_event"].is_set():
                return {"ok": False, "code": "RECORD_CANCELLED", "message": "Recording is being cancelled"}
            if not active.get("stop_action_id"):
                active["stop_action_id"] = f"vision_capture_stop_recording_{uuid4().hex}"
                active["stop_at_monotonic"] = time.monotonic()
                active["save_event"].set()
                if active["state"] != "encoding":
                    active["state"] = "finishing"
            return {"ok": True, "state": "queued", "action_id": active["stop_action_id"],
                    "recording_id": active["action_id"], "filename": Path(active["path"]).name,
                    "message": "Saving recording; completion will be reported asynchronously"}

    def stop(self):
        with self._recording_lock:
            active = self._active_recording
            if not active:
                return {"ok": True, "state": "idle"}
            if not active.get("finished"):
                active["state"] = "stopping"
                active["cancel_event"].set()
            process = active.get("process")
        self._terminate_encoder(process)
        active["thread"].join(timeout=6)
        return {"ok": True,
                "state": "stopping" if active["thread"].is_alive() else "idle",
                "action_id": active["action_id"]}

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "info":
            return self._info()
        if action == "list":
            return self._list_media(args)
        if action == "delete":
            return self._delete_media(args)
        if action == "capture_photo":
            return self._capture_photo(args)
        if action == "record_video":
            return self._start_video_recording(args)
        if action == "start_recording":
            return self._start_video_recording(args, manual=True)
        if action == "stop_recording":
            return self._stop_recording()
        if action == "stop":
            return self.stop()
        return None

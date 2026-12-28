#!/usr/bin/env python3
"""
drivers/unitree/r1/device.py — Unitree R1-EDU 设备插件。

设计原则：
  - 一个设备 = 一个 tool，tool schema 含 type 字段（sensor / actuator）
  - sensor：只读声明，驱动启动时自动 start，数据通过 ROS2 topic 输出
  - actuator：单 tool + action 参数分发操作
  - start/stop 不暴露给 LLM，由驱动生命周期管理

插件：
  MicPlugin          (sensor)    — UDP multicast → ROS2 topic
  NativeTtsPlugin    (actuator)  — R1 内置 TTS + 音量控制
  SpeakerPlugin      (actuator)  — PCM 音频流播放
  LedPlugin          (actuator)  — LED 灯带控制
  LocoStatePlugin    (sensor)    — DDS OdomModeState → ROS2 topic
  LocoPlugin         (actuator)  — 运动控制 (H2 LocoClient)
  StatePlugin        (sensor)    — DDS LowState → IMU/battery/joints ROS2 topic
  AsrPlugin          (sensor)    — DDS ASR results → ROS2 topic
  CameraPlugin       (sensor)    — GStreamer H.264 RTP → MJPEG ROS2 topic
"""

import json
import queue
import socket
import struct
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import String
from audio_msgs.msg import AudioChunk

from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient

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
        s = socket.socket(socket.AF_DGRAM)
        s.connect(("192.168.123.1", 1))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return ""


# ── MicPlugin (sensor) ───────────────────────────────────────────────────────

def _pcm_has_variation(pcm: bytes) -> bool:
    """Return whether a PCM-16LE chunk contains more than one sample value."""
    sample_count = len(pcm) // 2
    if sample_count < 2:
        return False
    samples = struct.unpack_from(f"<{sample_count}h", pcm)
    return min(samples) != max(samples)


class _MicNode(Node):
    def __init__(self, topic: str):
        super().__init__("r1_mic")
        self._topic  = topic
        self._pub    = self.create_publisher(AudioChunk, topic, _LOW_LAT_QOS)
        self._sock:   socket.socket | None = None
        self._thread: threading.Thread | None = None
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
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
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
        self._thread = threading.Thread(target=self._pump, daemon=True)
        self._thread.start()
        self.get_logger().info(f"Capture started — multicast {MIC_GROUP_IP}:{MIC_PORT}")
        return self._topic

    def stop_capture(self) -> None:
        if self._sock:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None
        self.state = "idle"
        self.get_logger().info("Capture stopped")

    def _pump(self) -> None:
        buf = bytearray()
        while self._sock is not None:
            try:
                data = self._sock.recv(65536)
                buf.extend(data)
            except socket.timeout:
                continue
            except OSError:
                break
            self._packet_count += 1
            self._last_packet_ts = time.monotonic()
            while len(buf) >= CHUNK_BYTES:
                chunk = bytes(buf[:CHUNK_BYTES])
                del buf[:CHUNK_BYTES]
                if _pcm_has_variation(chunk):
                    self._varying_chunk_count += 1
                msg = AudioChunk()
                msg.format = "pcm_16k_16bit_mono"
                msg.data = chunk
                self._pub.publish(msg)


class MicPlugin:
    PREFIX = "mic"

    def __init__(self, plugin_config: dict, namespace: str, executor):
        self._topic = f"/{namespace}/mic/audio"
        self._node = _MicNode(self._topic)
        executor.add_node(self._node)

    def get_tool(self) -> dict:
        return {
            "name": "mic",
            "type": "sensor",
            "multiInstance": False,
            "description": f"R1 4-mic array — noise-reduced PCM 16kHz/16bit/mono. Publishes to {self._topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._topic, "format": "audio/pcm-16k"}],
        }

    def start(self) -> None:
        self._node.start_capture()  # start capture early but no self-check here

    def stop(self) -> None:
        self._node.stop_capture()

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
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

    def _self_check(self) -> tuple[str, str]:
        """Verify mic pipeline: multicast receiving + ROS2 topic subscribable.

        Check 1: multicast packets arriving (in-process).
        Check 1b: PCM actually varies (voice wake-up mode off → flat PCM).
        Check 2: ROS2 topic receivable from a subprocess (avoids same-process
                 FastDDS intra-participant matching issues).
        """
        import time as _t

        # Check 1: multicast receiving
        if self._node._packet_count == 0:
            deadline = _t.monotonic() + 3.0
            while _t.monotonic() < deadline and self._node._packet_count == 0:
                _t.sleep(0.1)
        if self._node._packet_count == 0:
            self._node.state = "error"
            return "error", "no multicast packets received in 3s"

        # The robot can keep sending flat PCM while voice wake-up mode is off.
        # Require a new chunk with actual sample variation before start succeeds.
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


# ── NativeTtsPlugin (actuator) ────────────────────────────────────────────────

class NativeTtsPlugin:
    PREFIX = "tts"

    def __init__(self, plugin_config: dict, namespace: str, executor, audio_client: AudioClient):
        self._client = audio_client

    def get_tool(self) -> dict:
        return {
            "name": "tts",
            "type": "actuator",
            "multiInstance": False,
            "description": "R1 on-board TTS engine — synthesize text to robot speech, control volume",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["speak", "get_volume", "set_volume"],
                        "description": "Action to perform",
                    },
                    "text":   {"type": "string",  "description": "Text to speak"},
                    "voice":  {"type": "integer", "description": "Voice ID: 0=Chinese, 1=English"},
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

APP_NAME = "r1_speaker"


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
    # +80ms/block overrun of the MCU's queue. On R1 every call additionally
    # crosses rpc_proxy's IPC queue, so the per-block cost is less predictable
    # still and a bounded deadline matters more.
    MAX_LEAD_S = 0.24

    # Sentinel meaning "utterance finished, flush what you have now".
    _END_OF_UTTERANCE = object()

    # EOF magic: 8 bytes (4 samples [1,-1,1,-1])，标记 utterance 结束
    AUDIO_EOF_MAGIC = b'\x01\x00\xff\xff\x01\x00\xff\xff'

    def __init__(self, audio_client: AudioClient):
        super().__init__("r1_speaker")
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
        self._muted = False  # interrupt 后静默，丢弃后续 chunks 直到 EOF
        # Clear stale PlayStream session from previous container run (MCU keeps state across reboot)
        self._client.PlayStop(APP_NAME)
        self.get_logger().info("SpeakerNode ready")

    def start_play(self, topic: str) -> str:
        if self._sub is not None:
            if self._topic == topic:
                return self._topic
            self.stop_play()
        self._topic = topic
        self._muted = False  # 新 start 时清除静默
        self._sub = self.create_subscription(
            AudioChunk, topic, self._on_chunk, _LOW_LAT_QOS,
        )
        self.state = "ready"
        self.get_logger().info(f"[speaker] subscribed to {topic}")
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
        self._pause_event.set()
        self._interrupt_flag.set()
        if self._drain_thread is not None:
            self._drain_thread.join(timeout=2)
            self._drain_thread = None
        self._interrupt_flag.clear()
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

    def interrupt(self) -> dict:
        """立即中止播放：清空 buffer，停止 SDK，保持 subscription。"""
        with self._lock:
            self._interrupt_flag.set()
            while not self._buf.empty():
                try:
                    self._buf.get_nowait()
                except queue.Empty:
                    break
            self._pending_bytes = 0
            try:
                self._client.PlayStop(APP_NAME)
            except Exception as e:
                self.get_logger().warn(f"[speaker] interrupt PlayStop error: {e}")
            if self._drain_thread is not None and self._drain_thread.is_alive():
                self._drain_thread.join(timeout=1)
                self._drain_thread = None
            self._interrupt_flag.clear()
            self._pause_event.set()
            self._draining.clear()
            self._muted = True  # 静默：丢弃后续 TTS chunks 直到 EOF
            self.state = "ready"
        self.get_logger().info("[speaker] interrupted — buffer cleared, muted until EOF")
        return {"state": "ready", "action": "interrupted"}

    def pause(self) -> dict:
        """暂停播放：停止 SDK，保留 buffer。"""
        with self._lock:
            if self.state not in ("playing", "ready"):
                return {"state": self.state, "error": "not playing"}
            self._pause_event.clear()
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
            self._pause_event.set()
            if self._drain_thread is None or not self._drain_thread.is_alive():
                if not self._buf.empty():
                    self._start_drain()
        self.get_logger().info("[speaker] resumed")
        return {"state": "playing"}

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
            return

        # Muted 状态：interrupt 后丢弃来自旧 utterance 的 chunks
        if self._muted:
            self._last_chunk_time = now
            return

        self._buf.put(pcm)
        # 只统计「等待 drain 启动」期间攒下的字节。drain 运行时这些 chunk 是被
        # 消耗掉的，计入就会让计数器一路涨到整句大小 —— 等 drain 因
        # EXIT_AFTER_IDLE 自行退出后，下一句的第一个 chunk 就满足了 prefill。
        # 旧代码读 _buf.qsize() 时天然没有这个问题，因为那是个派生量。
        if not self._draining.is_set():
            self._pending_bytes += len(pcm)
        self._last_chunk_time = now
        if self.state == "ready":
            self.state = "playing"
        if (not self._draining.is_set() and self.state == "playing"
                and self._pending_bytes >= self.PREFILL_BYTES):
            self._start_drain()
        elif not self._draining.is_set() and self.state == "playing" and self._flush_timer is None:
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
            if self._interrupt_flag.is_set():
                return
            if not self._pause_event.wait(timeout=0.1):
                continue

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
        if self.state == "playing":
            self.state = "ready"
        self.get_logger().info(
            f"[speaker] drain finished: blocks={play_idx} "
            f"max_idle={max_idle * self.EMPTY_POLL_S:.1f}s"
        )

    def _play_merged(self, pcm: bytes, idx: int, deadline: float | None) -> float | None:
        """Send one block; return the wall-clock deadline for the next one."""
        if self._interrupt_flag.is_set():
            return deadline
        duration = len(pcm) / 32000
        t0 = time.monotonic()
        try:
            code, data = self._client.PlayStream(APP_NAME, "0", pcm)
            if code != 0:
                self.get_logger().error(f"[speaker] PlayStream error code={code}")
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
            # PlayStream (plus rpc_proxy) is the bottleneck — stop accruing a
            # debt we cannot pay off and re-anchor on the current time.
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
            "description": "R1 speaker — subscribes to ROS2 topic and streams PCM-16k audio to robot speaker",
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

    def _play_startup_sound(self) -> None:
        """Play startup PCM by directly calling PlayStream in small blocks with pacing."""
        import pathlib
        pcm_path = pathlib.Path(__file__).parent / 'resource' / 'startup_beep.pcm'
        try:
            pcm = pcm_path.read_bytes()
            block_size = 9600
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
        if action in ("start", "play"):
            topic = args.get("input_topic", "")
            if not topic:
                return {"error": "Missing input_topic"}
            self._node.stop_play()
            threading.Thread(target=self._play_startup_sound, daemon=True).start()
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


# ── SmartMotionPlugin (actuator) ─────────────────────────────────────────

class SmartMotionPlugin:
    """统一打断/暂停控制卡片。协调 speaker + loco 的中止和暂停。"""
    PREFIX = "smart_motion"

    def __init__(self, plugin_config: dict, namespace: str, executor,
                 speaker_plugin=None, loco_plugin=None, loco_servo_plugin=None,
                 relative_move_plugin=None):
        self._speaker = speaker_plugin
        self._loco = loco_plugin
        # Every path that drives the chassis must be interrupted together:
        # `loco_servo` (10 Hz stream), `loco_relative_move` (20 Hz closed-loop
        # worker), and `loco` (explicit velocity command).
        self._loco_servo = loco_servo_plugin
        self._relative_move = relative_move_plugin

    def get_tool(self) -> dict:
        return {
            "name": "smart_motion",
            "type": "actuator",
            "multiInstance": False,
            "description": "SmartMotion — 统一运动/输出控制，提供打断、暂停、恢复能力",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["interrupt_all", "interrupt_speak", "interrupt_motion",
                                 "pause_speak", "resume_speak", "status"],
                        "description": "Action to perform",
                    },
                },
                "required": ["action"],
                "x-action-params": {
                    "interrupt_all":    {"params": [], "description": "中止所有输出（语音+动作同时停止）"},
                    "interrupt_speak":  {"params": [], "description": "中止语音播放，清空待播队列"},
                    "interrupt_motion": {"params": [], "description": "停止机器人当前运动"},
                    "pause_speak":      {"params": [], "description": "暂停语音播放（保留未播内容，可恢复）"},
                    "resume_speak":     {"params": [], "description": "恢复之前暂停的语音播放"},
                    "status":           {"params": [], "description": "查询当前输出状态（语音/运动）"},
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
        if action == "interrupt_all":
            r1 = self._do_interrupt_speak()
            r2 = self._do_interrupt_motion()
            return {"speak": r1, "motion": r2}
        elif action == "interrupt_speak":
            return self._do_interrupt_speak()
        elif action == "interrupt_motion":
            return self._do_interrupt_motion()
        elif action == "pause_speak":
            if self._speaker:
                return self._speaker._node.pause()
            return {"error": "no speaker plugin"}
        elif action == "resume_speak":
            if self._speaker:
                return self._speaker._node.resume()
            return {"error": "no speaker plugin"}
        elif action == "status":
            status_out = {
                "speak": self._speaker.dispatch("info", {}) if self._speaker else None,
                "motion": self._loco.dispatch("info", {}) if self._loco else None,
            }
            if self._relative_move is not None:
                status_out["loco_relative_move"] = self._relative_move.dispatch("info", {})
            return status_out
        return None

    def _do_interrupt_speak(self) -> dict | None:
        if self._speaker:
            return self._speaker._node.interrupt()
        return {"error": "no speaker plugin"}

    def _do_interrupt_motion(self) -> dict | None:
        """Stop all paths to the chassis.

        Active streaming and closed-loop writers are stopped **before**
        `loco.stop_move`: stopping them after would leave a window in which a
        worker's next command restarts the robot the operator just stopped.
        """
        out = {}
        if self._loco_servo:
            out["loco_servo"] = self._loco_servo.dispatch("pause", {})
        if self._relative_move and (
            getattr(self._relative_move, "busy", False)
            or getattr(self._relative_move, "faulted", False)
        ):
            out["loco_relative_move"] = self._relative_move.dispatch("stop_move", {})
        if self._loco:
            out["loco"] = self._loco.dispatch("stop_move", {})
        if not out:
            return {"error": "no loco plugin"}
        # Keep the old single-card shape when that is all there is, so nothing
        # reading this response has to learn a new one for no reason.
        return out["loco"] if list(out) == ["loco"] else out


# ── LedPlugin (actuator) ─────────────────────────────────────────────────────

class LedPlugin:
    PREFIX = "led"

    # State priority: higher number = higher priority
    _PRIORITY = {'idle': 0, 'hearing': 1, 'thinking': 3, 'speaking': 4, 'error': 5}
    # Auto-timeout per state (seconds). None = must be explicitly overridden.
    _TIMEOUT = {'idle': None, 'hearing': 1.2, 'thinking': 60, 'speaking': 120, 'error': 5}
    # State → solid color (R1 has no animation support, only solid colors)
    _COLORS = {
        'idle':     (0, 0, 0),
        'hearing':  (0, 80, 255),
        'thinking': (80, 40, 255),
        'speaking': (0, 200, 220),
        'error':    (255, 0, 0),
    }

    def __init__(self, plugin_config: dict, namespace: str, executor, audio_client: AudioClient):
        self._client = audio_client
        self._state = 'idle'
        self._state_lock = threading.Lock()
        self._timeout_timer = None

    def get_tool(self) -> dict:
        return {
            "name": "led",
            "type": "actuator",
            "multiInstance": False,
            "description": "R1 LED strip — state-driven (hook-triggered) or manual RGB control",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["state", "set", "off"],
                        "description": "Action to perform",
                    },
                    "state": {
                        "type": "string",
                        "enum": ["idle", "hearing", "thinking", "speaking", "error"],
                        "description": "Target LED state (for action=state)",
                    },
                    "r": {"type": "integer", "description": "Red 0-255"},
                    "g": {"type": "integer", "description": "Green 0-255"},
                    "b": {"type": "integer", "description": "Blue 0-255"},
                },
                "required": ["action"],
                "x-action-params": {
                    "state": {"params": ["state"], "description": "Transition LED to semantic state (priority-managed)"},
                    "set":   {"params": ["r", "g", "b"], "description": "Manual RGB override (bypasses state machine)"},
                    "off":   {"params": [], "description": "Turn off LED (resets state to idle)"},
                },
                "x-hooks": {
                    "on_hearing":    {"action": "state", "params": {"state": "hearing"}},
                    "on_thinking":   {"action": "state", "params": {"state": "thinking"}},
                    "on_speaking":   {"action": "state", "params": {"state": "speaking"}},
                    "on_idle":       {"action": "state", "params": {"state": "idle"}},
                    "on_error":      {"action": "state", "params": {"state": "error"}},
                },
            },
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        self._cancel_timeout()

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": self._state}
        if action == "stop":
            self._transition('idle')
            return {"state": "idle"}
        if action == "state":
            new_state = args.get("state", "idle")
            if new_state not in self._PRIORITY:
                return {"error": f"unknown state: {new_state}"}
            self._transition(new_state)
            return {"state": self._state}
        elif action == "set":
            self._transition('idle')
            r = int(args.get("r", 0))
            g = int(args.get("g", 0))
            b = int(args.get("b", 0))
            ret = self._client.LedControl(r, g, b)
            return {"ret": ret, "r": r, "g": g, "b": b}
        elif action == "off":
            self._transition('idle')
            return {"state": "idle"}
        return None

    def _transition(self, new_state: str):
        """Priority-based state transition."""
        with self._state_lock:
            if new_state not in ('idle', 'error'):
                if self._PRIORITY.get(new_state, 0) <= self._PRIORITY.get(self._state, 0):
                    return
            self._state = new_state

        self._cancel_timeout()
        color = self._COLORS.get(new_state, (0, 0, 0))
        self._client.LedControl(*color)

        timeout = self._TIMEOUT.get(new_state)
        if timeout:
            expected_state = new_state
            def _timeout_cb(expected=expected_state):
                with self._state_lock:
                    if self._state != expected:
                        return
                self._transition('idle')
            self._timeout_timer = threading.Timer(timeout, _timeout_cb)
            self._timeout_timer.daemon = True
            self._timeout_timer.start()

    def _cancel_timeout(self):
        if self._timeout_timer:
            self._timeout_timer.cancel()
            self._timeout_timer = None


# ── LocoStatePlugin (sensor) ─────────────────────────────────────────────────

def _timespec_ms(stamp):
    """`unitree_go.msg.dds_.TimeSpec_` as epoch milliseconds, or None.

    Returns None rather than 0 for anything unreadable, so that
    `resolve_stamp_ms` sees "no stamp" instead of "1970" — the two produce the
    same fallback but only one of them says why in the sample.
    """
    try:
        sec = int(stamp.sec)
        nanosec = int(stamp.nanosec)
    except (AttributeError, TypeError, ValueError):
        return None
    if sec <= 0 and nanosec <= 0:
        return None
    return sec * 1000 + nanosec // 1_000_000


class _LocoStateNode(Node):
    """Subscribes to DDS rt/odommodestate (IMUState_) and republishes as JSON to ROS2."""

    _ODOM_INTERVAL = 0.1  # 10 Hz throttle

    def __init__(self, odom_topic: str, motion_topic: str = ""):
        super().__init__("r1_loco_state")
        self._odom_pub = self.create_publisher(String, odom_topic, _LOW_LAT_QOS)
        # Second publisher, carrying the same reading in motus.odom/1. Published
        # *alongside* the vendor-shaped topic above rather than replacing it:
        # that one has consumers not visible from inside this bundle, and a 10 Hz
        # duplicate is much cheaper than finding out which.
        self._motion_pub = (self.create_publisher(String, motion_topic, _LOW_LAT_QOS)
                            if motion_topic else None)
        self._last_state: dict = {}
        self._lock = threading.Lock()
        self._last_odom_time: float = 0.0
        self._samples = 0
        self._subscribed = False
        self._subscribe_error = ""
        self._odom_topic_name = odom_topic
        # Every reading received since the last publish, as twist rows. The
        # robot sends at ~495 Hz and this card publishes at 10, so the window
        # holds about fifty of them; they are averaged rather than thrown away.
        # Touched only on the DDS callback thread.
        self._burst: list = []
        self._burst_size = 0
        self._stamp_ms = 0
        self._stamp_provenance: dict = {}
        self._listeners: list = []
        self._listeners_lock = threading.Lock()

        # Deferred until the DDS link is up, instead of attempted once in the
        # constructor. The old version caught the failure, logged one warning,
        # and left the card registered and declaring `topic_out` — so a robot
        # whose network interface came up three seconds late published nothing
        # for the rest of the day while looking perfectly healthy. See
        # common/dds_link.py.
        from common import dds_link as _dds_link

        link = _dds_link.get_link() or _dds_link.install()
        self._link = link
        link.on_ready(self._subscribe)

    def _subscribe(self) -> None:
        """Runs on the DDS link's thread once the domain is live."""
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
            self._odom_sub = ChannelSubscriber("rt/odommodestate", SportModeState_)
            self._odom_sub.Init(self._on_odom, 10)
            self._subscribed = True
            self._subscribe_error = ""
            self.get_logger().info(
                f"LocoStateNode subscribed rt/odommodestate → {self._odom_topic_name}")
        except Exception as exc:                               # noqa: BLE001
            self._subscribe_error = f"{type(exc).__name__}: {exc}"
            self.get_logger().warn(
                f"LocoStateNode: failed to subscribe rt/odommodestate: {exc}")

    def health(self) -> dict:
        """Whether this node is actually receiving, not merely constructed.

        **"Subscribed" and "receiving" are different facts** and only the second
        one means the topic has data — on r1_sz the robot was publishing
        `rt/odommodestate` at 495 Hz while this card's topic was empty, and
        nothing anywhere distinguished the two states.
        """
        out = {"subscribed": self._subscribed, "samples": self._samples,
               "dds": self._link.status() if self._link else None,
               # Raw readings behind the last published average. Around 50 on a
               # healthy link; 1 means the robot is publishing at our own rate
               # and there is nothing to average; 0 means nothing arrived in the
               # window and every axis of that sample was `null`.
               "odom_burst_samples": self._burst_size,
               **self._stamp_provenance,
               # **Measured on r1_sz, 2026-09-24**, with `scripts/probe_r1_odom_frame.py`
               # against a tape-measured 3 m straight walk and a human-observed
               # loop. Recorded here rather than only in a commit message because
               # it is the kind of number the next person will otherwise re-derive
               # from the same two days of walking a robot.
               #
               # `frame: "body"` is **correct**. Fitting one complex gain per
               # hypothesis separates scale from rotation, and the body hypothesis
               # needs +0.2 deg of extra rotation while the world one needs -144;
               # the straight walk then integrates straight (path/net = 1.03).
               # This was a real risk, not a formality: the numbers come off
               # `rt/odommodestate`, whose `position` *is* odometry-frame, and had
               # the velocity been too, `vx`/`vy` would swap at any non-zero
               # heading — rule 3's failure, which produces plausible numbers
               # rather than an error and which nothing in either repo detects.
               #
               # `velocity` reads about **20% high**: 3.62 m over a measured 3 m.
               # Deliberately not corrected here. One measurement against an
               # approximate distance is not a calibration, and a scalar baked in
               # would make a wrong number look authoritative — the same trap as
               # scaling a depth threshold per robot. It is well inside the margin
               # that matters: navi's stuck detector fires below 20% of the
               # commanded speed, and reading 20% high cannot push a stalled robot
               # over that.
               #
               # `wz` is good: two independent full turns in place read 362.9 deg
               # and 349.1 deg against a commanded 360, and agreed with the yaw
               # taken from `imu.rpy` to within 0.4% in both. Worth having
               # measured rather than assumed — it is the axis navi's ego-motion
               # compensation leans on hardest, and nothing else in this project
               # would have caught it being wrong.
               "odom_measured": (
                   "frame=body 已在 r1_sz 实测确认（旋转拟合 +0.2°，world 假设需 -144°）。"
                   "velocity 量级偏高约 20%（实测 3 m 直线报 3.62 m），未做补偿。"
                   "wz 准确（原地整圈实测 362.9° / 349.1°，真值 360°）。"),
               # Why `pose` stays `null` — and this one is worth stating as a
               # measurement, because "legged dead reckoning drifts" understates
               # it by a lot. `position` is not a drifting estimate of where the
               # robot is; over a 3 m straight walk it reported 0.81 m and never
               # left a 0.53 x 0.61 m box, with a path 2.3x its own net
               # displacement — so it loses the *shape* of the trajectory, not
               # just the origin. Anything that accumulates it gets a map of a
               # robot that shuffled in place.
               "position_unusable": (
                   "rt/odommodestate 的 position 不可用：3 m 直线实测只报 0.81 m（短 73%），"
                   "且路程是净位移的 2.3 倍 —— 形状也丢了。因此 pose 恒为 null。")}
        if self._subscribe_error:
            out["error"] = self._subscribe_error
        if self._subscribed and self._samples == 0:
            out["message"] = ("已订阅 rt/odommodestate 但一条都没收到 —— "
                              "机器人在发但我们收不到，或者它确实没在发")
        return out

    def add_listener(self, listener) -> None:
        """Register an in-process 495 Hz `(vx, vy, yaw_rate, roll, pitch, yaw)` callback."""
        with self._listeners_lock:
            if listener not in self._listeners:
                self._listeners.append(listener)

    def remove_listener(self, listener) -> None:
        with self._listeners_lock:
            if listener in self._listeners:
                self._listeners.remove(listener)

    def _notify_listeners(self, msg) -> None:
        with self._listeners_lock:
            listeners = tuple(self._listeners)
        if not listeners:
            return
        try:
            vel = msg.velocity
            rpy = msg.imu_state.rpy
            vx = float(vel[0])
            vy = float(vel[1])
            rate = float(msg.yaw_speed)
            roll, pitch, yaw = float(rpy[0]), float(rpy[1]), float(rpy[2])
        except Exception:                                      # noqa: BLE001
            return
        for fn in listeners:
            try:
                fn(vx, vy, rate, roll, pitch, yaw)
            except Exception as exc:                           # noqa: BLE001
                self.get_logger().warn(f"odom listener failed: {exc}")

    def _on_odom(self, msg) -> None:
        """Every reading is measured; one in fifty is published.

        The throttle used to return here, before anything was read off the
        message, so forty-nine readings out of fifty were discarded unseen and
        the fiftieth was published raw. Now the cheap part — six scalars and a
        timestamp — runs on every reading and the expensive part (the dict, the
        JSON, the two publishes) still runs at 10 Hz. See `common.odom.mean_twist`
        for why decimating a 495 Hz signal to 10 Hz without averaging is not a
        neutral choice.
        """
        now = time.monotonic()
        self._notify_listeners(msg)
        self._accumulate(msg)
        if now - self._last_odom_time < self._ODOM_INTERVAL:
            return
        self._last_odom_time = now

        try:
            imu = msg.imu_state
            state = {
                "mode":          msg.mode,
                "gait_type":     msg.gait_type,
                "body_height":   msg.body_height,
                "position":      list(msg.position),
                "velocity":      list(msg.velocity),
                "yaw_speed":     msg.yaw_speed,
                "imu": {
                    "quaternion":    list(imu.quaternion),
                    "gyroscope":     list(imu.gyroscope),
                    "accelerometer": list(imu.accelerometer),
                    "rpy":           list(imu.rpy),
                },
            }
        except AttributeError:
            # Fallback if message type differs
            state = {"raw": str(msg)}

        with self._lock:
            self._last_state = state
            self._samples += 1
        out = String()
        out.data = json.dumps(state)
        self._odom_pub.publish(out)
        self._publish_motion(state)

    def _accumulate(self, msg) -> None:
        """Read one vendor message into the averaging window. ~495 Hz — stay cheap.

        Only the six twist axes and the timestamp are taken. The vendor block
        (`mode`, `gait_type`, IMU) is read at publish time from the message that
        happens to be current, because averaging a gait enum is meaningless and
        the cost of building that dict fifty times over is not worth paying.

        The vendor stamp is resolved per reading rather than per publish: which
        of the two clocks is usable is a property of the reading, and the answer
        is wanted for the reading whose time we are about to quote.
        """
        # Nothing drains the window when there is no motus.odom/1 publisher, so
        # filling it would be a 495 Hz leak for the life of the process.
        if self._motion_pub is None:
            return
        try:
            from common.odom import resolve_stamp_ms

            velocity = msg.velocity
            row = [
                velocity[0] if len(velocity) > 0 else None,
                velocity[1] if len(velocity) > 1 else None,
                # `velocity[2]`, roll rate and pitch rate stay `None`, not zero.
                # R1's third velocity component has no documented meaning (Go1's
                # driver calls the same field `velocity_index_2_raw`, which says
                # it plainly), and this message carries no roll or pitch rate at
                # all. Reporting zero would claim this robot measured no vertical
                # motion, which is a different statement from the true one — and
                # the one that makes a stuck-detector fire on a robot that simply
                # cannot answer.
                None, None, None,
                msg.yaw_speed,
            ]
            stamp_ms, provenance = resolve_stamp_ms(
                vendor_ms=_timespec_ms(getattr(msg, "stamp", None)),
                received_ms=int(time.time() * 1000),
            )
        except Exception as exc:                              # noqa: BLE001
            # A message shape we cannot read is not an averaging window of zeros.
            # Dropping the reading leaves the window holding only what was
            # understood, and an empty window publishes all-`None`.
            self.get_logger().warn(f"motus.odom/1 read failed: {exc}")
            return
        self._burst.append(row)
        self._stamp_ms = stamp_ms
        self._stamp_provenance = provenance

    def _publish_motion(self, state: dict) -> None:
        """The averaged window as one motus.odom/1 sample.

        `state` supplies only the vendor block; every number a consumer acts on
        comes from the window. The two therefore describe slightly different
        instants — the twist is the last 100 ms, the gait enum is right now —
        which is correct for what each is: one is a measurement to be filtered,
        the other a label to be reported.
        """
        if self._motion_pub is None:
            return
        try:
            from common.odom import build_sample, mean_twist

            burst, self._burst = self._burst, []
            self._burst_size = len(burst)
            sample = build_sample(
                # When the reading was taken, when that is knowable — see
                # `resolve_stamp_ms`. It used to be `time.time()` at publish, i.e.
                # up to 100 ms of throttle plus a DDS hop after the measurement,
                # and this driver's own checklist asks for the other one.
                stamp_ms=self._stamp_ms or int(time.time() * 1000),
                twist=mean_twist(burst),
                vendor={"mode": state.get("mode"),
                        "gait_type": state.get("gait_type"),
                        "body_height": state.get("body_height"),
                        "rpy": (state.get("imu") or {}).get("rpy"),
                        # How many raw readings this average came from. Zero means
                        # the window was empty and every axis is `null` — worth
                        # being able to tell apart from a robot that stopped.
                        "samples": self._burst_size,
                        **self._stamp_provenance},
            )
        except Exception as exc:                              # noqa: BLE001
            self.get_logger().warn(f"motus.odom/1 publish failed: {exc}")
            return
        message = String()
        message.data = json.dumps(sample)
        self._motion_pub.publish(message)


class LocoStatePlugin:
    PREFIX = "loco_state"

    # Which axes of the six this chassis genuinely measures. `vz`/`wx`/`wy` are
    # absent rather than listed-and-null so a consumer can decide at start
    # whether it can do its job at all, instead of discovering it at 10 Hz.
    ODOM_AXES = ("vx", "vy", "wz")

    def __init__(self, plugin_config: dict, namespace: str, executor):
        self._odom_topic = f"/{namespace}/loco/state"
        self._motion_topic = f"/{namespace}/state/odom"
        self._node = _LocoStateNode(self._odom_topic, self._motion_topic)
        executor.add_node(self._node)

    @property
    def node(self) -> _LocoStateNode:
        return self._node

    def _odom_interface(self) -> dict:
        from common.odom import build_interface

        return build_interface(
            provides=self.ODOM_AXES,
            rate_hz=10,
            # Legged dead reckoning. Good for "how fast am I going" and "how far
            # have I turned in the last few seconds", useless as an absolute
            # position and must not be accumulated into a map.
            pose_drift="unbounded",
        )

    def dispatch(self, action: str, args: dict):
        if action == "info":
            return self._info()
        return None

    def _info(self) -> dict:
        """What this card is actually doing, as opposed to what it declares.

        `topic_out` promises 10 Hz unconditionally; this is where a reader finds
        out whether anything is coming out of it.
        """
        health = self._node.health()
        return {
            "state": "running" if health.get("samples") else "idle",
            "topic_out": [{"topic": self._odom_topic, "format": "data/json"},
                          {"topic": self._motion_topic, "format": "state/odom"}],
            "odom_interface": self._odom_interface(),
            **health,
        }

    def get_tool(self) -> dict:
        return {
            "name": "loco_state",
            "type": "sensor",
            "multiInstance": False,
            "description": f"R1 locomotion state (always active) — mode, velocity, position, body_height, IMU. Publishes at 10Hz to {self._odom_topic}, and the same reading as motus.odom/1 to {self._motion_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._odom_topic, "format": "data/json"},
                          {"topic": self._motion_topic, "format": "state/odom"}],
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {
                "state": "running",
                "topic_out": [{"topic": self._odom_topic, "format": "data/json"},
                              {"topic": self._motion_topic, "format": "state/odom"}],
                # Read once at start by anything that needs to know whether this
                # robot reports its own motion, and which axes of it.
                "odom_interface": self._odom_interface(),
            }
        return None


# ── LocoPlugin (actuator) ────────────────────────────────────────────────────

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
        resp = _urllib.urlopen(req, timeout=5, context=ctx)
        print(f"[Loco] ACP notify {action_id} -> {resp.status} "
              f"({_LOCO_AGENT_CORE_URL})", flush=True)
    except Exception as e:
        # agent-core's barrier is now waiting on this callback. If it never lands the
        # turn stalls until x-completion times out, so make the failure loud.
        print(f"[Loco] ACP notify FAILED for {action_id} -> {_LOCO_AGENT_CORE_URL}: "
              f"{type(e).__name__}: {e}", flush=True)


class LocoPlugin:
    """R1 locomotion control via LocoClient RPC (sport service) + ArmClient (arm service).

    FSM IDs: 0=zero_torque, 1=damp, 4=stance(locked_stand), 701=lie2standup, 702=standup2lie, 811=start(walk/run)
    """
    PREFIX = "loco"

    # All available arm actions from arm service (id → name)
    ARM_ACTIONS = {
        11: "blow_kiss_with_both_hands",
        12: "blow_kiss_with_left_hand",
        13: "blow_kiss_with_right_hand",
        15: "both_hands_up",
        17: "clamp",
        18: "high_five",
        19: "hug",
        22: "refuse",
        23: "right_hand_up",
        24: "ultraman_ray",
        25: "wave_under_head",
        26: "wave_above_head",
        27: "shake_hand",
        28: "box_left_hand_win",
        29: "box_right_hand_win",
        30: "box_both_hand_win",
        31: "extend_right_arm_forward",
        33: "right_hand_on_heart",
        34: "both_hands_up_deviate_right",
        35: "emphasize",
        36: "forward_push",
    }
    ARM_NAME_TO_ID = {v: k for k, v in ARM_ACTIONS.items()}

    def __init__(self, plugin_config: dict, namespace: str, executor, loco_client):
        self._client = loco_client
        self._namespace = namespace
        # Only one FSM sequence may be in flight. Async dispatch means the robot
        # now spends 6-13s mid-transition while the agent is free to send more
        # posture commands, and a second sequence starting on a half-standing robot
        # is how a "safe" call becomes a fall.
        self._fsm_busy = threading.Lock()
        self._fsm_active: str | None = None
        self._stop_move_ret: int | None = None
        # Whether a `move` is still in effect. `Move(..., True)` sets a velocity
        # that persists until StopMove, so "is this card driving the chassis"
        # is a fact only this plugin knows — and loco_servo has to ask it before
        # it starts writing to the same RpcProxy.
        self._moving = False
        # Set by LocoServoPlugin at construction. `loco` is built first, so the
        # link cannot be a constructor argument in this direction.
        self._servo = None

    def attach_servo(self, servo) -> None:
        """Let the streaming chassis card be paused before we drive it ourselves."""
        self._servo = servo

    def is_moving(self) -> bool:
        return self._moving

    def is_fsm_busy(self) -> bool:
        return self._fsm_busy.locked()

    def _preempt_servo(self, reason: str) -> bool:
        """An explicit `loco` action outranks a streaming policy.

        This direction is not negotiable: a person or the LLM saying "stop" or
        "go left" must win over a policy that is mid-plan, and the reverse would
        mean a policy could override a human instruction 100 ms after it was
        given.
        """
        if self._servo is None:
            return False
        return bool(self._servo.pause_for_explicit_command(reason))

    def get_tools(self) -> list:
        return [self._loco_tool(), self._switch_mode_tool(), self._arm_tool()]

    def _loco_tool(self) -> dict:
        return {
            "name": "loco",
            "type": "actuator",
            "multiInstance": False,
            "description": "R1 locomotion control — move, stop, get state",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["move", "stop_move"],
                        "description": "Action to perform",
                    },
                    "vx":         {"type": "number", "description": "Forward velocity m/s [-1, 1]"},
                    "vy":         {"type": "number", "description": "Lateral velocity m/s [-1, 1]"},
                    "vyaw":       {"type": "number", "description": "Yaw rotation rad/s [-2, 2]"},
                    "duration":   {"type": "number", "description": "Move duration in seconds. 0 or negative = move until explicit stop (default 0)"},
                },
                "required": ["action"],
                "x-action-params": {
                    "move":             {"params": ["vx", "vy", "vyaw", "duration"], "description": "Move with specified velocities. duration>0 for timed move via SetVelocity, 0 or negative for continuous until stop."},
                    "stop_move":        {"params": [],                                 "description": "Stop all movement immediately"},
                },
            },
        }

    # FSM state groups for safety checks
    _GROUND_STATES = {0, 1}       # zero_torque, damp — robot is on the ground
    _STANDING_STATES = {811}      # loco_mode — fully operational standing
    # FSM=4 (stance) is intermediate: allow both standup (continue) and lie-down (retreat)

    # 701/702 are the *motion in progress* states: the robot is physically moving
    # between postures and is neither down nor up. Measured on hardware: a healthy
    # standup2lie sits in 702 for ~6s, a healthy lie2standup sits in 701 for ~3s.
    #
    # Every guard used to ignore them, and `fsm_to_start` below defaulted unknown
    # readings to "start from step 0" -- i.e. ZeroTorque() on a robot that is
    # halfway through standing up. While switch_mode was synchronous the window
    # could not be observed (dispatch blocked, and the ACP barrier held back the
    # next actuator); async dispatch opens it for the full 6-9s.
    _TRANSITIONAL_STATES = {701, 702}

    # Which transitional state a posture change must pass through. Reaching the
    # target without ever seeing it means the robot got there by falling, not by
    # lowering/raising itself -- both transitions last several seconds, so 1s
    # polling cannot miss them.
    _EXPECTED_TRANSIT = {"standup2lie": 702, "lie2standup": 701}

    _FSM_NAMES = {
        0: "zero_torque", 1: "damp", 4: "stance",
        701: "lie2standup (in progress)", 702: "standup2lie (in progress)",
        811: "loco_mode",
    }

    def _switch_mode_tool(self) -> dict:
        return {
            "name": "switch_mode",
            "type": "actuator",
            "multiInstance": False,
            "description": "R1 posture switch. "
                           "lie2standup=安全起立序列(躺→站), standup2lie=安全躺下序列(站→躺), "
                           "emergency_stop=紧急阻尼(任何状态，接受摔倒风险), "
                           "get_current_mode=查询当前姿态。"
                           "起立/躺下是异步的：立即返回 action_id，动作完成后回调通知。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "mode": {
                        "type": "string",
                        # damp / zero_torque used to be exposed here. They are the only
                        # way for the model to go limp directly, they only ever made
                        # sense on the ground, and having four ways to "lie down" in one
                        # enum invited the model to pick a raw motor mode when it wanted
                        # a posture change. The model only needs lie/stand; the internal
                        # ZeroTorque/Damp steps still run inside lie2standup, and
                        # emergency_stop remains the one explicit way to go limp.
                        "enum": ["lie2standup", "standup2lie",
                                 "emergency_stop", "get_current_mode"],
                        "description": "Target posture, or get_current_mode to query current state.",
                    },
                },
                "required": ["mode"],
                # lie2standup / standup2lie run a multi-step FSM sequence that takes
                # ~12s. They return immediately with an action_id and fire the ACP
                # callback when the sequence ends, so the agent can keep reasoning
                # (and keep talking) while the robot moves.
                #
                # No "actions" filter here: agent-core matches it against
                # args["action"] (mcp_client.py:504), and this tool's parameter is
                # named "mode" -- a filter would never match. Without one every
                # dispatch is eligible, and the real gate becomes whether the
                # response carries an action_id (mcp_client.py:511). emergency_stop
                # and get_current_mode are single RPCs that return in milliseconds and
                # deliberately return no action_id, so they stay synchronous.
                #
                # timeout mirrors _run_fsm_sequence's worst case: 4 steps x 15s
                # step_timeout plus interval and settle, with margin.
                "x-completion": {"timeout": 90},
            },
        }

    def _arm_tool(self) -> dict:
        action_names = sorted(self.ARM_NAME_TO_ID.keys())
        return {
            "name": "arm",
            "type": "actuator",
            "multiInstance": False,
            "description": "R1 arm/hand gesture control — directly execute predefined arm actions. Auto-enables arm SDK before executing. By default releases arm SDK 4s after execution.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": action_names + ["stop", "release"],
                        "description": "Arm gesture to perform, 'stop' to interrupt, or 'release' to release arm SDK control",
                    },
                    "release_after_done": {
                        "type": "boolean",
                        "description": "Auto-release arm SDK 4s after action completes (default true)",
                    },
                },
                "required": ["action"],
            },
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        self._client.StopMove()
        self._moving = False

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            if args.get("_tool_name") == "arm":
                code, data = self._client.ArmStop()
                return {"ret": code, "data": data}
            return {"state": "idle"}
        if action == "info":
            return None
        if action == "move":
            vx   = max(-1.0, min(1.0, float(args.get("vx",   0))))
            vy   = max(-1.0, min(1.0, float(args.get("vy",   0))))
            vyaw = max(-2.0, min(2.0, float(args.get("vyaw", 0))))
            duration = float(args.get("duration", 0))

            # Before touching the chassis, not after: otherwise this command and
            # the policy's next one race, and which one the robot ends up obeying
            # depends on timing nobody controls.
            preempted = self._preempt_servo(f"loco.move({vx}, {vy}, {vyaw})")

            if duration > 0:
                ret = self._client.SetVelocity(vx, vy, vyaw, duration)
                # SetVelocity stops by itself, so it leaves no standing claim on
                # the chassis for loco_servo to trip over.
                self._moving = False
            else:
                ret = self._client.Move(vx, vy, vyaw, True)
                # Persists until StopMove. Zero velocity is still a claim: the
                # card is holding the chassis at rest, and a second writer would
                # be fighting that just as much as a moving one.
                self._moving = True

            out = {"ret": ret, "vx": vx, "vy": vy, "vyaw": vyaw, "duration": duration}
            if preempted:
                out["preempted_loco_servo"] = True
            return out
        elif action == "stop_move":
            preempted = self._preempt_servo("loco.stop_move")
            ret = self._client.StopMove()
            self._moving = False
            out = {"ret": ret}
            if preempted:
                out["preempted_loco_servo"] = True
            return out
        elif action == "switch_mode":
            mode = args.get("mode", "")
            code, current_fsm = self._client.GetFsmId()
            print(f"[fsm] switch_mode(mode={mode!r}): GetFsmId -> fsm={current_fsm} "
                  f"(code={code})", flush=True)
            if code != 0:
                # Every guard below keys off current_fsm. Acting on a failed read is
                # how a "safe" call turns into a collapse, so refuse instead.
                print(f"[fsm] switch_mode: REFUSED, cannot read FSM (code={code})", flush=True)
                return {"error": f"Cannot read current FSM state (code={code}). "
                                 f"Refusing to switch posture."}

            if mode == "emergency_stop":
                print("[fsm] emergency_stop: Damp() regardless of state", flush=True)
                ret = self._client.Damp()
                print(f"[fsm] emergency_stop: Damp() -> ret={ret}", flush=True)
                return {"ret": ret, "mode": "emergency_stop",
                        "warning": "Emergency damp executed regardless of state"}

            # Everything below moves the robot between postures. None of it is safe
            # to start while a previous transition is still running, so both the
            # measured FSM and our own in-flight flag have to be clear first.
            if mode in ("lie2standup", "standup2lie"):
                if current_fsm in self._TRANSITIONAL_STATES:
                    print(f"[fsm] {mode}: REFUSED, robot is mid-transition "
                          f"(fsm={current_fsm})", flush=True)
                    return {"error": f"Robot is still changing posture "
                                     f"(fsm={current_fsm}: "
                                     f"{self._FSM_NAMES.get(current_fsm)}). "
                                     f"Wait for the current action to report完成 "
                                     f"before switching again."}
                if self._fsm_busy.locked():
                    print(f"[fsm] {mode}: REFUSED, a sequence is already running "
                          f"({self._fsm_active})", flush=True)
                    return {"error": f"A posture change ({self._fsm_active}) is already "
                                     f"running. Wait for its completion callback."}

            if mode == "lie2standup":
                if current_fsm == 811:
                    print("[fsm] lie2standup: already standing, no-op", flush=True)
                    return {"info": "Robot is already in loco mode (standing)", "fsm_id": 811}
                # Full sequence: zero_torque(0) → damp(1) → stance(4) → start(811)
                all_steps = [
                    ("ZeroTorque",  0, "zero_torque"),
                    ("Damp",        1, "damp"),
                    ("Stance",      4, "stance"),
                    ("Lie2StandUp", 811, "lie2standup"),
                ]
                # Skip completed steps based on current FSM.
                #
                # This used to be `fsm_to_start.get(current_fsm, 0)` -- any FSM the
                # table did not recognise fell through to "start at step 0", i.e.
                # ZeroTorque() on a robot whose posture we did not understand. 701
                # and 702 (transition in progress) are exactly such values, and they
                # are caught above; anything else is a state we have no plan for, so
                # refuse rather than guess and drop the robot.
                fsm_to_start = {0: 1, 1: 2, 4: 3}
                if current_fsm not in fsm_to_start:
                    print(f"[fsm] lie2standup: REFUSED, unrecognised fsm={current_fsm}",
                          flush=True)
                    return {"error": f"Unrecognised FSM state {current_fsm} "
                                     f"({self._FSM_NAMES.get(current_fsm, 'unknown')}). "
                                     f"Refusing to run the stand-up sequence from here."}
                start_idx = fsm_to_start[current_fsm]
                steps = all_steps[start_idx:]
                print(f"[fsm] lie2standup: from fsm={current_fsm}, skipping {start_idx} step(s), "
                      f"running {[s[2] for s in steps]}", flush=True)
                return self._async_fsm(mode, steps)

            elif mode == "standup2lie":
                if current_fsm in self._GROUND_STATES:
                    print(f"[fsm] standup2lie: already down (fsm={current_fsm}), no-op", flush=True)
                    return {"info": "Robot is already lying down", "fsm_id": current_fsm}
                if current_fsm == 4:
                    # From stance: enter loco first, then lie down
                    steps = [("Start", 811, "start"), ("StandUp2Lie", 1, "standup2lie")]
                    print(f"[fsm] standup2lie: from stance (fsm=4), running "
                          f"{[s[2] for s in steps]}", flush=True)
                    return self._async_fsm(mode, steps)
                if current_fsm not in self._STANDING_STATES:
                    print(f"[fsm] standup2lie: REFUSED, unrecognised fsm={current_fsm}",
                          flush=True)
                    return {"error": f"Unrecognised FSM state {current_fsm} "
                                     f"({self._FSM_NAMES.get(current_fsm, 'unknown')}). "
                                     f"Refusing to run the lie-down sequence from here."}
                # From 811 (loco mode): stop movement first, then lie down safely.
                # StopMove + the settle sleep run inside the worker thread too --
                # leaving them here would keep dispatch blocked for a second and
                # defeat the point of going async.
                steps = [("StandUp2Lie", 1, "standup2lie")]
                print(f"[fsm] standup2lie: from fsm={current_fsm}, StopMove first, then "
                      f"{[s[2] for s in steps]}", flush=True)
                return self._async_fsm(mode, steps, stop_first=True)

            elif mode in ("zero_torque", "damp"):
                # Removed from the tool enum: these are raw motor modes, not postures,
                # and they were the only way for the model to go limp directly. Kept as
                # an explicit refusal so a stale cached schema or a hand-made call gets
                # a clear answer instead of silently dropping the robot.
                print(f"[fsm] switch_mode: REFUSED removed mode {mode!r}", flush=True)
                return {"error": f"'{mode}' is no longer available. "
                                 f"Use standup2lie to lie down, or emergency_stop "
                                 f"if the robot must go limp immediately."}

            elif mode == "get_current_mode":
                code, fsm_id = self._client.GetFsmId()
                FSM_DESCRIPTIONS = {
                    0: "lying down, zero torque mode",
                    1: "lying down, damping mode",
                    4: "locked standing (intermediate, unstable)",
                    811: "standing, locomotion mode",
                }
                desc = FSM_DESCRIPTIONS.get(fsm_id, f"unknown state")
                return {"fsm_id": fsm_id, "description": desc}

            else:
                return {"error": f"Unknown mode: {mode}. "
                                 f"Available: lie2standup, standup2lie, emergency_stop, get_current_mode"}
        # ── Arm actions (tool_name="arm", action = gesture name) ────────────────
        elif action == "release":
            # release_arm (id=99) puts hands down
            self._client.ArmEnable()
            code, data = self._client.ArmExecuteById(99)
            return {"ret": code, "data": data}
        elif action in self.ARM_NAME_TO_ID:
            # Auto-enable arm SDK, then execute
            self._client.ArmEnable()
            action_id = self.ARM_NAME_TO_ID[action]
            code, data = self._client.ArmExecuteById(action_id)
            # Schedule auto-release after 4s unless opted out
            release_after = args.get("release_after_done", True)
            if release_after and code == 0:
                self._schedule_arm_release()
            return {"ret": code, "action": action, "action_id": action_id, "data": data}
        return None

    # ── FSM sequence helpers ──────────────────────────────────────────────────

    def _run_fsm_sequence(self, steps: list) -> dict:
        """Execute FSM sequence in subprocess (no GIL contention).
        steps = [(method_name, target_fsm_id, step_name), ...]"""
        result = self._client.RunFsmSequence(steps, interval=1.0, step_timeout=15.0)
        if result is None:
            return {"error": "RPC timeout during sequence execution"}
        return result

    def _async_fsm(self, mode: str, steps: list, stop_first: bool = False) -> dict:
        """Launch an FSM sequence in the background, return an action_id immediately.

        The sequence takes ~10-13s. Running it synchronously froze the whole agent
        turn for that long -- no reasoning, no speech, nothing. Now dispatch returns
        at once and the ACP callback reports the outcome.

        Claiming _fsm_busy here rather than in the worker closes the window between
        "dispatch decided to go" and "the thread got scheduled": two calls arriving
        together would both pass the check in dispatch and both start moving the
        robot.
        """
        from uuid import uuid4
        if not self._fsm_busy.acquire(blocking=False):
            print(f"[fsm] {mode}: REFUSED at launch, {self._fsm_active} still running",
                  flush=True)
            return {"error": f"A posture change ({self._fsm_active}) is already running. "
                             f"Wait for its completion callback."}
        action_id = f"r1_fsm_{uuid4().hex[:8]}"
        self._fsm_active = action_id
        print(f"[fsm] {action_id}: dispatching async, mode={mode} "
              f"steps={[s[2] for s in steps]} stop_first={stop_first}", flush=True)
        try:
            threading.Thread(
                target=self._acp_fsm_sequence,
                args=(action_id, mode, steps, stop_first),
                daemon=True,
            ).start()
        except Exception:
            self._fsm_active = None
            self._fsm_busy.release()
            raise
        return {"status": "executing", "mode": mode, "action_id": action_id}

    def _acp_fsm_sequence(self, action_id: str, mode: str, steps: list,
                          stop_first: bool = False):
        """Worker: run the sequence, then fire the ACP callback.

        The callback must go out on every path, and _fsm_busy must be released on
        every path. Swallowing an exception here would leave agent-core's barrier
        waiting out the full 90s timeout for a sequence that already died, and would
        wedge the plugin against every future posture change.
        """
        t0 = time.monotonic()
        print(f"[fsm] {action_id}: worker started (thread={threading.current_thread().name})",
              flush=True)
        try:
            if stop_first:
                ret = self._client.StopMove()
                if ret != 0:
                    # StopMove is what clears residual motion before the lie-down.
                    # It is not fatal on its own (it returns non-zero on healthy runs
                    # too), but "lie down while still moving" is the leading theory
                    # for a controlled descent degrading into a collapse, so carry it
                    # into the result rather than dropping it.
                    print(f"[fsm] {action_id}: WARNING StopMove() -> ret={ret} (non-zero)",
                          flush=True)
                else:
                    print(f"[fsm] {action_id}: StopMove() -> ret={ret}", flush=True)
                self._stop_move_ret = ret
                time.sleep(1.0)
            print(f"[fsm] {action_id}: entering RunFsmSequence at t={time.monotonic()-t0:.2f}s",
                  flush=True)
            result = self._run_fsm_sequence(steps)
        except Exception as e:
            print(f"[fsm] {action_id}: worker raised {type(e).__name__}: {e}", flush=True)
            result = {"error": f"{type(e).__name__}: {e}"}
        finally:
            self._fsm_active = None
            self._fsm_busy.release()

        status = "error" if result.get("error") else "completed"
        elapsed = time.monotonic() - t0

        # Did the robot actually move through the posture, or just arrive at the
        # target? A healthy standup2lie sits in 702 for ~6s and lie2standup in 701
        # for ~3s, so 1s polling cannot miss them. Reaching damp without ever seeing
        # 702 means the robot got down by falling -- which is what happened on
        # 2026-09-02 and was reported as a clean "completed".
        expected = self._EXPECTED_TRANSIT.get(mode)
        seen = result.get("fsm_seen") or {}
        if status == "completed" and expected is not None:
            observed = seen.get(mode, [])
            if expected not in observed:
                status = "error"
                result = {**result,
                          "error": f"{mode} reached its target without ever passing "
                                   f"through {expected} "
                                   f"({self._FSM_NAMES.get(expected)}). The robot did "
                                   f"not perform a controlled transition.",
                          "anomaly": "missing_transitional_state",
                          "expected_transitional": expected,
                          "fsm_observed": observed}
                print(f"[fsm] {action_id}: ANOMALY {mode} never entered {expected}; "
                      f"observed={observed} -- treating as error, not completion",
                      flush=True)

        if stop_first:
            result = {**result, "stop_move_ret": self._stop_move_ret}
        print(f"[fsm] {action_id}: {status} after {elapsed:.2f}s -> {result}", flush=True)
        if status == "completed" and not result.get("fsm_measured", True):
            # The final FSM could not be read, so "completed" is the target we aimed
            # at, not the state the robot is in. Say so rather than implying evidence.
            print(f"[fsm] {action_id}: WARNING final FSM unreadable; "
                  f"reporting target {result.get('fsm_target')} unverified", flush=True)
        _loco_acp_notify(action_id, status,
                         {"mode": mode, "elapsed_s": round(elapsed, 2), **result},
                         tool="switch_mode")
        print(f"[fsm] {action_id}: ACP callback sent (status={status})", flush=True)

    # ── Arm helpers ───────────────────────────────────────────────────────────

    def _schedule_arm_release(self):
        """Schedule arm SDK release after 4 seconds."""
        import threading
        # Cancel any pending release timer
        if hasattr(self, '_arm_release_timer') and self._arm_release_timer is not None:
            self._arm_release_timer.cancel()
        self._arm_release_timer = threading.Timer(6.0, self._do_arm_release)
        self._arm_release_timer.daemon = True
        self._arm_release_timer.start()

    def _do_arm_release(self):
        """Execute release_arm action (id=99) to put hands down, then release SDK."""
        try:
            code, data = self._client.ArmExecuteById(99)  # release_arm
            print(f"[arm] auto-release_arm: code={code}", flush=True)
        except Exception as e:
            print(f"[arm] auto-release error: {e}", flush=True)


# ── AsrPlugin (sensor) ───────────────────────────────────────────────────────

class _AsrNode(Node):
    """Subscribes to DDS rt/audio_msg (String_) and republishes ASR results to ROS2."""

    def __init__(self, topic: str):
        super().__init__("r1_asr")
        self._topic = topic
        self._pub = self.create_publisher(String, topic, _LOW_LAT_QOS)
        self._last_index: int = -1

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
            self._asr_sub = ChannelSubscriber("rt/audio_msg", String_)
            self._asr_sub.Init(self._on_msg, 10)
            self.get_logger().info(f"AsrNode subscribed rt/audio_msg → {topic}")
        except Exception as e:
            self.get_logger().warn(f"AsrNode: failed to subscribe rt/audio_msg: {e}")

    def _on_msg(self, msg) -> None:
        try:
            payload = json.loads(msg.data_)
        except (json.JSONDecodeError, AttributeError):
            return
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
                "R1 built-in ASR — offline speech recognition results "
                "(text, angle/DOA, confidence, speaker_id, emotion). "
                f"Publishes to {self._topic}"
            ),
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._topic, "format": "data/json"}],
        }

    def start(self) -> None:
        pass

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


# R1 motor index → URDF joint name mapping (26-DoF, mode_machine=1, PR mode)
# Based on R1 documentation: joint_motor_sequence
_R1_JOINT_NAMES = [
    # 0-5: left leg
    'left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint',
    'left_knee_joint', 'left_ankle_pitch_joint', 'left_ankle_roll_joint',
    # 6-11: right leg
    'right_hip_pitch_joint', 'right_hip_roll_joint', 'right_hip_yaw_joint',
    'right_knee_joint', 'right_ankle_pitch_joint', 'right_ankle_roll_joint',
    # 12-14: waist
    'waist_roll_joint', 'waist_yaw_joint', None,
    # 15-19: left arm
    'left_shoulder_pitch_joint', 'left_shoulder_roll_joint', 'left_shoulder_yaw_joint',
    'left_elbow_joint', 'left_wrist_roll_joint',
    # 20-21: empty (no wrist pitch/yaw in 26-DoF PR mode)
    None, None,
    # 22-26: right arm
    'right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint',
    'right_elbow_joint', 'right_wrist_roll_joint',
    # 27-28: empty
    None, None,
    # 29-30: head
    'head_pitch_joint', 'head_yaw_joint',
    # 31-34: padding
    None, None, None, None,
]


# ── StatePlugin (sensor) ─────────────────────────────────────────────────────

class _LowStateNode(Node):
    """Subscribes to DDS rt/lowstate + rt/lf/bmsstate + rt/lf/mainboardstate and republishes to ROS2."""

    _JOINTS_INTERVAL = 0.1     # 10 Hz
    _IMU_INTERVAL    = 0.05    # 20 Hz
    _BMS_INTERVAL    = 1.0     # 1 Hz
    _MAINBOARD_INTERVAL = 2.0  # 0.5 Hz

    def __init__(self, imu_topic: str, battery_topic: str, joints_topic: str, mainboard_topic: str):
        super().__init__("r1_low_state")
        self._imu_pub       = self.create_publisher(String, imu_topic,       _LOW_LAT_QOS)
        self._battery_pub   = self.create_publisher(String, battery_topic,   _LOW_LAT_QOS)
        self._joints_pub    = self.create_publisher(String, joints_topic,    _LOW_LAT_QOS)
        self._mainboard_pub = self.create_publisher(String, mainboard_topic, _LOW_LAT_QOS)
        self._last_imu:     dict = {}
        self._last_battery: dict = {}
        self._lock = threading.Lock()
        self._last_joints_time:    float = 0.0
        self._last_imu_time:       float = 0.0
        self._last_bms_time:       float = 0.0
        self._last_mainboard_time: float = 0.0

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
            self._lowstate_sub = ChannelSubscriber("rt/lowstate", LowState_)
            self._lowstate_sub.Init(self._on_state, 10)
            self.get_logger().info(f"LowStateNode subscribed rt/lowstate → {imu_topic}, {joints_topic}")
        except Exception as e:
            self.get_logger().warn(f"LowStateNode: failed to subscribe rt/lowstate: {e}")

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import BmsState_
            self._bms_sub = ChannelSubscriber("rt/lf/bmsstate", BmsState_)
            self._bms_sub.Init(self._on_bms, 10)
            self.get_logger().info(f"LowStateNode subscribed rt/lf/bmsstate → {battery_topic}")
        except Exception as e:
            self.get_logger().warn(f"LowStateNode: failed to subscribe rt/lf/bmsstate: {e}")

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import MainBoardState_
            self._mainboard_sub = ChannelSubscriber("rt/lf/mainboardstate", MainBoardState_)
            self._mainboard_sub.Init(self._on_mainboard, 10)
            self.get_logger().info(f"LowStateNode subscribed rt/lf/mainboardstate → {mainboard_topic}")
        except Exception as e:
            self.get_logger().warn(f"LowStateNode: failed to subscribe rt/lf/mainboardstate: {e}")

    def _on_state(self, msg) -> None:
        now = time.monotonic()

        # IMU: throttle to 20 Hz
        if now - self._last_imu_time >= self._IMU_INTERVAL:
            self._last_imu_time = now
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

        # Joints: throttle to 10 Hz
        now = time.monotonic()
        if now - self._last_joints_time >= self._JOINTS_INTERVAL:
            self._last_joints_time = now
            joints = []
            for i, m in enumerate(msg.motor_state):
                name = _R1_JOINT_NAMES[i] if i < len(_R1_JOINT_NAMES) else None
                if name is None:
                    continue  # skip empty/unused motor slots
                joints.append({
                    "idx": i,
                    "name": name,
                    "q": round(float(m.q), 4),
                    "dq": round(float(m.dq), 4),
                    "tau": round(float(m.tau_est), 3),
                    "temp": list(m.temperature),
                })
            joints_out = String()
            joints_out.data = json.dumps({"joints": joints, "imu_quat": list(msg.imu_state.quaternion)})
            self._joints_pub.publish(joints_out)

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

    def __init__(self, plugin_config: dict, namespace: str, executor):
        self._imu_topic       = f"/{namespace}/state/imu"
        self._battery_topic   = f"/{namespace}/state/battery"
        self._joints_topic    = f"/{namespace}/state/joints"
        self._mainboard_topic = f"/{namespace}/state/mainboard"
        self._node = _LowStateNode(self._imu_topic, self._battery_topic, self._joints_topic, self._mainboard_topic)
        executor.add_node(self._node)

    def get_tools(self) -> list:
        return [self._imu_tool(), self._battery_tool(), self._joints_tool(), self._mainboard_tool(), self._model_tool()]

    def _imu_tool(self) -> dict:
        return {
            "name": "imu",
            "type": "sensor",
            "multiInstance": False,
            "description": f"R1 IMU sensor — quaternion, gyroscope, accelerometer, rpy, temperature. Publishes to {self._imu_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._imu_topic, "format": "data/json"}],
        }

    def _battery_tool(self) -> dict:
        return {
            "name": "battery",
            "type": "sensor",
            "multiInstance": False,
            "description": f"R1 BMS battery — SOC%, SOH%, current(mA), voltage, cell voltages, temperature, charge cycles. Publishes at 1Hz to {self._battery_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._battery_topic, "format": "data/json"}],
        }

    def _joints_tool(self) -> dict:
        return {
            "name": "joints",
            "type": "sensor",
            "multiInstance": False,
            "description": f"R1 joint states — 35 motor slots (26 active DoF) with position(q), velocity(dq), torque(tau), temperature. Publishes at 10Hz to {self._joints_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._joints_topic, "format": "sensor/skeleton"}],
        }

    def _mainboard_tool(self) -> dict:
        return {
            "name": "mainboard",
            "type": "sensor",
            "multiInstance": False,
            "description": f"R1 mainboard state — temperature, fan state, system values. Publishes at 0.5Hz to {self._mainboard_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._mainboard_topic, "format": "data/json"}],
        }

    def _model_tool(self) -> dict:
        return {
            "name": "model",
            "type": "resource",
            "multiInstance": False,
            "description": "R1 robot URDF model for 3D visualization — kinematic chain with joint origins, axes, and limits",
            "inputSchema": {"type": "object", "properties": {}},
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def dispatch(self, action: str, args: dict) -> dict | None:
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
            return {"state": "running"}
        if action == "model":
            from pathlib import Path
            urdf_path = Path(__file__).parent / "resource" / "r1_model.urdf"
            if urdf_path.exists():
                return {"urdf": urdf_path.read_text()}
            return {"error": "URDF model file not found"}
        return None


# ── CameraPlugin (sensor) ────────────────────────────────────────────────────

class _CameraNode:
    """Manages a subprocess that receives H.264 RTP video and publishes MJPEG frames."""

    def __init__(self, main_topic: str, left_topic: str, right_topic: str, depth_topic: str):
        self._main_topic = main_topic
        self._left_topic = left_topic
        self._right_topic = right_topic
        self._depth_topic = depth_topic
        self._proc = None
        self.state = "idle"

    def start_capture(self) -> None:
        if self.state == "running":
            return
        import multiprocessing as mp
        ctx = mp.get_context("spawn")
        self._proc = ctx.Process(
            target=_run_camera_process,
            args=(self._main_topic, self._left_topic, self._right_topic, self._depth_topic),
            name="r1_camera",
            daemon=True,
        )
        self._proc.start()
        self.state = "running"
        print(f"[camera] subprocess started → pid={self._proc.pid}", flush=True)

    def stop_capture(self) -> None:
        if self._proc is not None and self._proc.is_alive():
            self._proc.terminate()
            self._proc.join(timeout=3.0)
            if self._proc.is_alive():
                self._proc.kill()
                self._proc.join(timeout=2.0)
        self._proc = None
        self.state = "idle"
        print("[camera] subprocess stopped", flush=True)


def _run_camera_process(main_topic: str, left_topic: str, right_topic: str, depth_topic: str) -> None:
    """Camera subprocess entry — independent GIL for full throughput on all 4 streams."""
    import subprocess as _subprocess
    import threading as _threading
    import rclpy
    from rclpy.node import Node as _Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from sensor_msgs.msg import CompressedImage as _CompressedImage

    _QOS = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.VOLATILE,
    )

    rclpy.init()
    node = _Node("r1_camera")
    main_pub  = node.create_publisher(_CompressedImage, main_topic, _QOS)
    left_pub  = node.create_publisher(_CompressedImage, left_topic, _QOS)
    right_pub = node.create_publisher(_CompressedImage, right_topic, _QOS)
    depth_pub = node.create_publisher(_CompressedImage, depth_topic, _QOS)

    procs = []
    threads = []

    def start_stream(port: int, publisher, name: str, rotate_cw: bool = False):
        cmd = [
            "gst-launch-1.0", "-q",
            "udpsrc", f"port={port}", "!",
            "application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96", "!",
            "rtph264depay", "!",
            "avdec_h264", "!",
            "videoconvert", "!",
        ]
        if rotate_cw:
            cmd.extend(["videoflip", "method=clockwise", "!"])
        cmd.extend(["jpegenc", "quality=75", "!", "fdsink", "fd=1"])
        try:
            proc = _subprocess.Popen(cmd, stdout=_subprocess.PIPE, stderr=_subprocess.DEVNULL)
            procs.append(proc)
            t = _threading.Thread(target=read_frames, args=(proc, publisher, name), daemon=True)
            t.start()
            threads.append(t)
        except FileNotFoundError:
            node.get_logger().error(f"gst-launch-1.0 not found — stream {name} disabled")

    def read_frames(proc, publisher, name: str):
        buf = bytearray()
        CHUNK = 65536
        while proc.poll() is None:
            data = proc.stdout.read(CHUNK)
            if not data:
                break
            buf.extend(data)
            while True:
                soi = buf.find(b'\xff\xd8')
                if soi == -1:
                    buf.clear()
                    break
                eoi = buf.find(b'\xff\xd9', soi + 2)
                if eoi == -1:
                    if soi > 0:
                        del buf[:soi]
                    break
                frame = bytes(buf[soi:eoi + 2])
                del buf[:eoi + 2]
                msg = _CompressedImage()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.format = "jpeg"
                msg.data = frame
                publisher.publish(msg)

    # Start all 4 streams
    start_stream(5001, main_pub, "main", rotate_cw=True)
    start_stream(5002, left_pub, "left")
    start_stream(5003, right_pub, "right")
    start_stream(5000, depth_pub, "depth")

    node.get_logger().info("Camera capture started (4 streams in subprocess)")

    try:
        # Keep process alive until terminated
        for t in threads:
            t.join()
    except KeyboardInterrupt:
        pass
    finally:
        for proc in procs:
            try:
                proc.terminate()
                proc.wait(timeout=2)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        node.destroy_node()
        rclpy.shutdown()


class CameraPlugin:
    PREFIX = "camera"

    def __init__(self, plugin_config: dict, namespace: str, executor):
        self._main_topic  = f"/{namespace}/camera/main"
        self._left_topic  = f"/{namespace}/camera/left"
        self._right_topic = f"/{namespace}/camera/right"
        self._depth_topic = f"/{namespace}/camera/depth"
        self._node = _CameraNode(self._main_topic, self._left_topic, self._right_topic, self._depth_topic)

    def _camera_info(self, tool_name: str, topic: str, fmt: str) -> list:
        """This port's optics — `motus.camera/1`, see `camera_specs.py`.

        The numbers live in a module that does not import rclpy, so they can be
        asserted on a laptop. A field of view that is wrong by a factor of 1.6
        does not raise anything; it makes the robot refuse doorways while the
        depth map reports clear ahead.
        """
        from camera_specs import declare

        return declare(tool_name, topic, fmt)

    def get_tools(self) -> list:
        return [self._main_tool(), self._left_tool(), self._right_tool(), self._depth_tool()]

    def _main_tool(self) -> dict:
        return {
            "name": "camera_main",
            "type": "sensor",
            "multiInstance": False,
            "description": f"R1 main camera (1280x720 @ 30fps) — H.264 decoded to MJPEG. Publishes to {self._main_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._main_topic, "format": "image/jpeg"}],
        }

    def _left_tool(self) -> dict:
        return {
            "name": "camera_left",
            "type": "sensor",
            "multiInstance": False,
            "description": f"R1 left stereo camera (544x448) — H.264 decoded to MJPEG. Publishes to {self._left_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._left_topic, "format": "image/jpeg"}],
        }

    def _right_tool(self) -> dict:
        return {
            "name": "camera_right",
            "type": "sensor",
            "multiInstance": False,
            "description": f"R1 right stereo camera (544x448) — H.264 decoded to JPEG. Publishes to {self._right_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._right_topic, "format": "image/jpeg"}],
        }

    def _depth_tool(self) -> dict:
        return {
            "name": "camera_depth",
            "type": "sensor",
            "multiInstance": False,
            "description": f"R1 depth camera (544x448 @ 10fps) — H.264 decoded to JPEG. Publishes to {self._depth_topic}",
            "inputSchema": {"type": "object", "properties": {}},
            "topic_out": [{"topic": self._depth_topic, "format": "image/jpeg"}],
        }

    def start(self) -> None:
        self._node.start_capture()

    def stop(self) -> None:
        self._node.stop_capture()

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            tool_name = args.get('_tool_name', '')
            topic_map = {
                'camera_main':  (self._main_topic,  'image/jpeg'),
                'camera_left':  (self._left_topic,  'image/jpeg'),
                'camera_right': (self._right_topic, 'image/jpeg'),
                'camera_depth': (self._depth_topic, 'image/jpeg'),
            }
            if tool_name in topic_map:
                topic, fmt = topic_map[tool_name]
                return {"state": self._node.state,
                        "topic_out": [{"topic": topic, "format": fmt}],
                        "camera_info": self._camera_info(tool_name, topic, fmt)}
            return {"state": self._node.state}
        return None

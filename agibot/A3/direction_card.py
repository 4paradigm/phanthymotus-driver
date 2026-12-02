"""A3 Ultra sound-direction card: remote capture worker plus the MCP plugin.

Where the audio comes from
--------------------------
The ES7210 four-microphone array is on the **HDU** (`10.42.10.10`:
`card 2: es7210soundmica`, an RK3588 I2S codec).  This driver runs on the **ADU**
(`10.42.10.11`, a Jetson) -- that is where docker, `/opt/phanthy-motus` and
Agent Core live, and where `embodied-agibot-a3` is deployed.  The ADU's own sound
cards are Tegra virtual PCM devices, playback only, so a local
`arecord -D hw:2,0` there can never work.

So capture is **pulled over SSH**, the same way `x-humanoid/tianyi2.0` and
`unitree/g1` already capture a remote microphone: `sshpass` + `ssh` runs
`arecord` on the unit that owns the device and this process reads raw PCM from
its stdout.  Measured from the ADU against the real HDU: one second of
`-c 4 -r 16000 -f S16_LE` is exactly 128000 bytes, and the four channels are
genuinely distinct (RMS 4.1/1.7/3.6/2.1, ch0 inverted against ch1..ch3), so the
array is a real multichannel source rather than one downmix copied four times.

Nothing has to be installed on the HDU: `sshd` and `arecord` are already there.
The image needs `openssh-client` and `sshpass` only.

Why not the vendor ROS topic
----------------------------
`/audiohal/audio/capture` exists and the `mic` card consumes it, so it was the
obvious candidate.  But that topic is a *downmix contract* for ASR: its
`info.channels` need not carry the array channels, and nothing on the robot
documents that it does.  ALSA on the HDU, by contrast, is measured to return the
four raw channels.  A direction estimator needs those, so the card reads the
device directly.

Worker/plugin split
-------------------
The worker owns the SSH pipe and the DOA; the plugin owns the published
observation.  They are joined by stdout JSON lines rather than by a typed ROS
topic (Bumi's `_internal/sound_direction`) because the plugin already publishes
on the core domain, and a second DDS context in the worker would buy nothing a
consumer needs.

Capture clock
-------------
`arecord` over SSH exposes no per-frame capture timestamp, so
`audio_window_start_us` / `audio_window_end_us` are published as **zero**.  That
is the documented "untrusted timing" value, not a placeholder: ASR must not
mistake publication time for capture time.
"""

from __future__ import annotations

import atexit
import json
import math
import os
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

try:  # imported as agibot.A3.direction_card
    from .sound_direction import (CHANNELS, MAX_BASIS_CONDITION, MAX_LAG_SAMPLES,
                                  MIN_BASIS_NORM, SAMPLE_RATE, SoundActivityGate,
                                  estimate_angle, estimate_signature, signed_angle)
except ImportError:  # main.py runs as /work/agibot/A3/main.py: flat module imports
    from sound_direction import (CHANNELS, MAX_BASIS_CONDITION, MAX_LAG_SAMPLES,
                                 MIN_BASIS_NORM, SAMPLE_RATE, SoundActivityGate,
                                 estimate_angle, estimate_signature, signed_angle)

DEFAULT_SSH_HOST = "10.42.10.10"
DEFAULT_SSH_USER = "agi"
DEFAULT_DEVICE = "hw:2,0"
DATA_DIR = Path("/opt/phanthy-motus/data/agibot_a3")
CALIBRATION_PATH = DATA_DIR / "sound_direction_calibration.json"
DEFAULT_CALIBRATION_PATH = Path(__file__).resolve().parent / "resource/sound_direction_calibration.json"
SETTINGS_PATH = DATA_DIR / "sound_direction_settings.json"
DEFAULT_PARAMETERS = {"sensitivity": "normal"}
# 门限档位含义由本表定义，面板按使用环境选择。
SENSITIVITY_GATE_PARAMS = {
    "normal": {"onset_level": 10.0, "onset_ratio": 2.0, "burst_level": 15.0, "burst_ratio": 4.0},
    "noisy":  {"onset_level": 20.0, "onset_ratio": 3.0, "burst_level": 30.0, "burst_ratio": 6.0},
}
# 方向刷新节流固定 100ms，与 Bumi 一致。
UPDATE_INTERVAL_MS = 100
# One read is 64 ms of four-channel S16_LE.
WINDOW_FRAMES = 1024
WINDOW_SAMPLES = CHANNELS * 1024
NO_EVENT_SECONDS = 1.0
_READY_LINE = "__A3_DIRECTION_READY__"
# The worker receives the HDU password through the environment, never argv:
# `ps` inside the container would otherwise show it.
_PASSWORD_ENV = "A3_SOUND_DIRECTION_SSH_PASSWORD"
_LEGACY_KEYS = ("onset_level", "onset_ratio", "burst_level", "burst_ratio",
                "update_interval_ms")
# SIGKILL does not exist on Windows, where a test host imports this module.
# The driver itself only ever runs on Linux; the fallbacks keep the module (and
# its tests) importable off-robot without pretending those signals work there.
_SIGTERM = getattr(signal, "SIGTERM", 15)
_SIGKILL = getattr(signal, "SIGKILL", 9)


def _qos_profile(depth=200):
    """BEST_EFFORT depth-200, matching Bumi's direction observation."""
    try:
        from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                               ReliabilityPolicy)
    except ImportError:  # dev checkout without ROS: rclpy also accepts an int
        return depth
    return QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                      history=HistoryPolicy.KEEP_LAST, depth=depth,
                      durability=DurabilityPolicy.VOLATILE)


def _string_type():
    from std_msgs.msg import String
    return String


def load_calibration() -> dict:
    """Use one complete, valid calibration; never mix signatures across files."""
    for path in (CALIBRATION_PATH, DEFAULT_CALIBRATION_PATH):
        try:
            data = json.loads(path.read_text())
        except (OSError, ValueError):
            continue
        if (isinstance(data, dict) and all(
                isinstance(data.get(name), list) and len(data[name]) == CHANNELS - 1
                and all(type(value) in (int, float) and math.isfinite(value)
                        and abs(value) <= MAX_LAG_SAMPLES for value in data[name])
                for name in ("front", "right"))):
            basis = np.column_stack((data["front"], data["right"]))
            if (np.min(np.linalg.norm(basis, axis=0)) >= MIN_BASIS_NORM
                    and np.linalg.cond(basis) <= MAX_BASIS_CONDITION):
                return {name: data[name] for name in ("front", "right")}
    return {}


def _valid_parameter(name: str, value) -> bool:
    # isinstance 先行：value 可能是 list/dict 等不可哈希值（手改坏的 settings.json），
    # 直接 in 会抛 TypeError 而不是回 False。
    return (name in DEFAULT_PARAMETERS and isinstance(value, str)
            and value in SENSITIVITY_GATE_PARAMS)


def _normalize_sensitivity(value):
    return {"high": "normal", "low": "noisy"}.get(value, value) if isinstance(value, str) else value


def _migrate_legacy(saved: dict) -> dict | None:
    """Map a legacy 5-key settings file onto presets in memory; never written back."""
    if set(saved) != set(_LEGACY_KEYS):
        return None

    def legacy_ok(key, value) -> bool:
        if key == "update_interval_ms":
            return type(value) is int and 50 <= value <= 1000
        if type(value) not in (int, float) or not math.isfinite(value):
            return False
        if key in ("onset_level", "burst_level"):
            return 1 <= value <= 1000
        return 1.05 <= value <= 10

    if any(not legacy_ok(key, saved[key]) for key in _LEGACY_KEYS):
        return None
    # 保留旧三档的归档边界，再将旧 high/normal 合并为普通环境。
    ratio = saved["onset_ratio"]
    if ratio < 2.25:
        return {"sensitivity": "normal"}
    return {"sensitivity": "noisy"}


def load_parameters() -> dict:
    try:
        saved = json.loads(SETTINGS_PATH.read_text())
    except Exception:
        return DEFAULT_PARAMETERS.copy()
    if not isinstance(saved, dict):
        return DEFAULT_PARAMETERS.copy()
    try:
        if set(saved) == set(DEFAULT_PARAMETERS):
            saved["sensitivity"] = _normalize_sensitivity(saved["sensitivity"])
            if all(_valid_parameter(key, value) for key, value in saved.items()):
                return dict(saved)
            return DEFAULT_PARAMETERS.copy()
        return _migrate_legacy(saved) or DEFAULT_PARAMETERS.copy()
    except Exception:
        # 任何形状的损坏内容都回默认，不让坏文件卡死控制面。
        return DEFAULT_PARAMETERS.copy()


def capture_command(host: str, user: str, password: str, device: str = DEFAULT_DEVICE,
                    channels: int = CHANNELS, rate: int = SAMPLE_RATE,
                    sample_format: str = "S16_LE") -> list:
    """The argv that reads raw PCM from the unit that owns the array.

    `sshpass` carries the password so it never reaches the remote command line
    (where `ps` would show it), and `ssh` is told not to consume stdin so the
    PCM pipe stays clean.  Host-key checking is disabled because the driver
    container has no known_hosts and the link is the robot's internal one;
    `x-humanoid/tianyi2.0` captures the same way.
    """
    remote = ("arecord -D {} -c {} -r {} -f {} -t raw -"
              .format(shlex.quote(device), int(channels), int(rate),
                      shlex.quote(sample_format)))
    return ["sshpass", "-p", password,
            "ssh", "-T",
            "-o", "StrictHostKeyChecking=no",
            "-o", "UserKnownHostsFile=/dev/null",
            "-o", "LogLevel=ERROR",
            "-o", "ConnectTimeout=6",
            f"{user}@{host}",
            remote]


class _RemotePcm:
    """Blocking four-channel S16_LE reader backed by an `ssh ... arecord` child."""

    def __init__(self, host, user, password, device, channels=CHANNELS,
                 frames=WINDOW_FRAMES, sample_rate=SAMPLE_RATE):
        self.host = host
        self.user = user
        self.password = password
        self.device = device
        self.channels = channels
        self.frames = frames
        self.sample_rate = sample_rate
        self.frame_bytes = frames * channels * 2
        self._process = None

    def command(self) -> list:
        return capture_command(self.host, self.user, self.password, self.device,
                               self.channels, self.sample_rate)

    def open(self) -> "_RemotePcm":
        for binary in ("sshpass", "ssh"):
            if shutil.which(binary) is None:
                raise RuntimeError(f"{binary} is unavailable in the driver image")
        # stderr is inherited, so ssh/arecord's own complaints reach the log.
        self._process = subprocess.Popen(
            self.command(), stdout=subprocess.PIPE, bufsize=0)
        return self

    def read(self):
        """Return exactly `frame_bytes`, or None once the stream has ended.

        A short read is impossible for the caller by construction: `read()` on
        an unbuffered pipe returns whatever one syscall produced, so the loop
        is what keeps a partial frame from being dropped.
        """
        if self._process is None or self._process.stdout is None:
            return None
        stream = self._process.stdout
        parts = []
        filled = 0
        while filled < self.frame_bytes:
            chunk = stream.read(self.frame_bytes - filled)
            if not chunk:
                return None
            parts.append(chunk)
            filled += len(chunk)
        return b"".join(parts)

    def close(self) -> None:
        process, self._process = self._process, None
        if process is None:
            return
        try:
            process.terminate()
            process.wait(timeout=2)
        except Exception:
            try:
                process.kill()
                process.wait(timeout=2)
            except Exception:
                pass
        for stream in (process.stdout, process.stderr):
            try:
                if stream is not None:
                    stream.close()
            except Exception:
                pass


def _emit(payload: dict) -> None:
    """One JSON observation per line; the plugin is the only reader."""
    print(json.dumps(payload, separators=(",", ":")), flush=True)


def _spawn_kwargs(posix=None) -> dict:
    """Put the worker in its own process group on POSIX.

    `start_new_session` exists only there, and the driver never runs on
    Windows, so it is not passed elsewhere (a test host must still be able to
    import this module).  `posix` is injectable so both branches are testable
    without mutating `os.name` process-wide.
    """
    if posix is None:
        posix = os.name == "posix"
    return {"start_new_session": True} if posix else {}


def _signal_process_tree(process, sig) -> None:
    if os.name == "posix":
        try:
            os.killpg(os.getpgid(process.pid), sig)
            return
        except OSError:
            pass        # already reaped, or not our group: fall through
    try:
        process.kill() if sig == _SIGKILL else process.terminate()
    except OSError:
        pass


def _terminate(process) -> None:
    """Stop the worker **and** the `ssh`/`arecord` it owns.

    Signalling the worker alone was the PR review's High finding: SIGTERM used
    to bypass the reader's only `close()` path and leave the capture child
    alive, holding `hw:2,0` on the HDU.  The next config-save restart then could
    not open the device.  The worker converts SIGTERM into SystemExit so it runs
    its own atexit hook, and killing the process group here is the backstop.
    """
    if process is None or process.poll() is not None:
        return
    _signal_process_tree(process, _SIGTERM)
    try:
        process.wait(timeout=2)
        return
    except subprocess.TimeoutExpired:
        pass
    _signal_process_tree(process, _SIGKILL)
    try:
        process.wait(timeout=2)
    except subprocess.TimeoutExpired:
        pass


def _exit_on_signal(signum, _frame):
    """Turn SIGTERM/SIGINT into a normal exit so the capture child is released."""
    raise SystemExit(128 + signum)


def _direction_subprocess(namespace: str, host: str = DEFAULT_SSH_HOST,
                          user: str = DEFAULT_SSH_USER, password: str | None = None,
                          device: str = DEFAULT_DEVICE) -> int:
    """Own the SSH capture and emit one JSON estimate per line on stdout.

    Runs in its own process so a blocked pipe read can never stall the MCP
    request thread, and so the driver can release the HDU device on stop.
    """
    from common import logsafe
    logsafe.install(check_fd=False)

    # Preferred over argv: `ps` inside the container must not show the password.
    password = password or os.environ.get(_PASSWORD_ENV, "")

    parameters = load_parameters()
    gate = SoundActivityGate(**SENSITIVITY_GATE_PARAMS[parameters["sensitivity"]])
    # See _terminate: the default SIGTERM action would skip reader.close() and
    # leave `arecord` running on the HDU.
    signal.signal(signal.SIGTERM, _exit_on_signal)
    signal.signal(signal.SIGINT, _exit_on_signal)
    reader = _RemotePcm(host, user, password, device)
    atexit.register(reader.close)

    recent: deque = deque(maxlen=8)   # Bumi's analysis window: at most 8 blocks
    next_check = 0.0
    last_result_at = None
    next_error_log = 0.0
    ready = False
    try:
        reader.open()
        while True:
            try:
                if (last_result_at is not None
                        and time.monotonic() - last_result_at >= NO_EVENT_SECONDS):
                    _emit({"event": "no_event"})
                    last_result_at = None
                raw = reader.read()
                if raw is None:
                    if not ready:
                        # Not one frame ever arrived: ssh failed to authenticate,
                        # arecord rejected the device, or something else already
                        # owns hw:2,0 on the HDU.  Exit non-zero instead of
                        # announcing a stream that produces nothing.
                        print(f"[direction] cannot capture from {user}@{host}:{device}: "
                              "no audio frames arrived", flush=True)
                        return 1
                    # The pipe died mid-session (sshd restart, HDU reboot, ...).
                    # Reopen rather than dying: the array is the only source.
                    reader.close()
                    time.sleep(1.0)
                    reader.open()
                    continue
                if not ready:
                    # Only now is the stream real, so only now may the plugin be
                    # told to report the card as running.
                    ready = True
                    print(_READY_LINE, flush=True)
                samples = np.frombuffer(raw, dtype="<i2")
                if samples.size % CHANNELS:
                    continue
                if not gate.accepts(samples):
                    # 停顿帧不参与定位，避免机器人的风扇声改变说话者角度。
                    recent.clear()
                    continue
                recent.append(samples)
                if sum(part.size for part in recent) < WINDOW_SAMPLES:
                    continue
                if time.monotonic() < next_check:
                    continue
                next_check = time.monotonic() + UPDATE_INTERVAL_MS / 1000
                calibration = load_calibration()
                if not {"front", "right"} <= calibration.keys():
                    continue
                signature = estimate_signature(
                    np.concatenate(tuple(recent)), CHANNELS, SAMPLE_RATE)
                if signature is None:
                    continue
                angle = estimate_angle(signature, calibration["front"], calibration["right"])
                if angle is None:
                    continue
                _emit({"angle_deg": signed_angle(angle),
                       "window_start_us": 0, "window_end_us": 0,
                       "published_us": time.time_ns() // 1000})
                last_result_at = time.monotonic()
            except Exception as exc:
                if time.monotonic() >= next_error_log:
                    print(f"[direction] capture error: {exc}", flush=True)
                    next_error_log = time.monotonic() + 0.5
                time.sleep(0.005)
    finally:
        reader.close()


class SoundDirectionPlugin:
    """A3 Ultra calibrated sound direction from the ES7210 four-mic array."""

    PREFIX = "sound_direction"
    ACTIONS = {
        "info": ([], "返回声源方向的权威状态、采集参数与输出话题"),
        "start": ([], "查询采集状态（永不启动子进程）"),
        "stop": ([], "返回空闲状态（不停止采集）"),
        "config": (["sensitivity"], "切换使用环境（normal/noisy），保存后重启采集"),
    }
    PROPERTIES = {"sensitivity": {"type": "string", "enum": ["normal", "noisy"]}}

    def __init__(self, nodes, plugin_config: dict | None = None):
        self.nodes = nodes
        self.config = dict(plugin_config or {})
        self._namespace = nodes.namespace
        self._output_topic = f"/{self._namespace}/sound_direction"
        self._host = str(self.config.get("ssh_host") or DEFAULT_SSH_HOST)
        self._user = str(self.config.get("ssh_user") or DEFAULT_SSH_USER)
        self._password = str(self.config.get("ssh_password") or "")
        self._device = str(self.config.get("device") or DEFAULT_DEVICE)
        self._proc = None
        self._process_lock = threading.RLock()
        self._last_direction = None
        self._last_direction_time = 0.0
        self._observation = {"state": "no_event"}
        self._String = _string_type()
        self._publisher = nodes.core.create_publisher(
            self._String, self._output_topic, _qos_profile())
        self._timer = None
        create_timer = getattr(getattr(nodes, "robot", None), "create_timer", None)
        if create_timer is not None:
            self._timer = create_timer(0.5, self._tick)

    # ---- observation plumbing ----------------------------------------

    def _publish_observation(self, payload: dict) -> None:
        self._observation = payload
        message = self._String()
        message.data = json.dumps(payload)
        try:
            self._publisher.publish(message)
        except Exception as exc:
            print(f"[direction] publish failed: {exc}", flush=True)

    def _tick(self) -> None:
        with self._process_lock:
            if (self._last_direction is not None
                    and time.monotonic() - self._last_direction_time >= 2.0):
                self._publish_observation({"state": "stale"})
            elif self._observation["state"] != "fresh":
                self._publish_observation(self._observation)

    def _on_worker_event(self, payload: dict) -> None:
        if payload.get("event") == "no_event":
            with self._process_lock:
                self._last_direction = None
                self._publish_observation({"state": "no_event"})
            return
        angle = payload.get("angle_deg")
        if not isinstance(angle, (int, float)) or not math.isfinite(angle):
            return
        if not -180 <= angle <= 180:
            return
        published_us = payload.get("published_us")
        timestamp_ms = (published_us // 1000
                        if isinstance(published_us, int) else int(time.time() * 1000))
        with self._process_lock:
            if self._proc is None or self._proc.poll() is not None:
                return
            self._last_direction = {"state": "fresh", "angle_deg": float(angle),
                                    "window_start_us": payload.get("window_start_us", 0),
                                    "window_end_us": payload.get("window_end_us", 0)}
            self._last_direction_time = time.monotonic()
            self._publish_observation({
                "state": "fresh", "trigger": "sound_activity",
                "timestamp_ms": timestamp_ms,
                "angle_deg": float(angle),
                "angle_convention": "robot_front_0_left_positive_ccw",
                "audio_window_start_us": payload.get("window_start_us", 0),
                "audio_window_end_us": payload.get("window_end_us", 0),
            })

    # ---- MCP surface --------------------------------------------------

    def get_tool(self) -> dict:
        from common.vendor_runtime import action_schema
        return {
            "name": "sound_direction", "type": "sensor", "multiInstance": False,
            "description": "A3 Ultra calibrated sound direction from the ES7210 microphone array",
            "inputSchema": action_schema(self.ACTIONS, self.PROPERTIES),
            # The HDU SSH password is a credential: package can only blank what
            # the tool declares (README_dev, x-sensitive), otherwise a shared
            # Solution ships it in clear text.
            "configSchema": {"type": "object", "properties": {
                "sensitivity": {
                    "type": "string", "title": "使用环境",
                    "default": "normal", "scope": "shared",
                    "oneOf": [
                        {"const": "normal", "title": "普通环境"},
                        {"const": "noisy",  "title": "嘈杂环境"},
                    ],
                    "description": (
                        "普通环境：日常室内使用，优先识别正常音量说话。"
                        "嘈杂环境：风扇或环境噪声较大时使用，需要更靠近或更大声说话。"
                    ),
                },
                "ssh_host": {
                    "type": "string", "title": "HDU 地址",
                    "default": DEFAULT_SSH_HOST, "scope": "shared",
                    "description": "拥有 ES7210 阵列的那台算力单元（HDU）",
                },
                "ssh_user": {
                    "type": "string", "title": "HDU 用户",
                    "default": DEFAULT_SSH_USER, "scope": "shared",
                },
                "ssh_password": {
                    "type": "string", "title": "HDU 密码",
                    "format": "password", "x-sensitive": True, "scope": "shared",
                },
            }},
            "topic_out": [{"topic": self._output_topic, "format": "sensor/sound-direction"}],
        }

    def get_tools(self) -> list:
        return [self.get_tool()]

    # ---- lifecycle ----------------------------------------------------

    def start(self) -> bool:
        with self._process_lock:
            if self._proc is not None and self._proc.poll() is None:
                return True
            if not load_calibration():
                print("[direction] calibration unavailable; worker not started", flush=True)
                return False
            if not self._password:
                print("[direction] ssh_password is not configured; worker not started",
                      flush=True)
                return False
            self._last_direction = None
            self._last_direction_time = 0.0
            proc = subprocess.Popen(
                [sys.executable, "-u", "-c",
                 "import sys; "
                 "sys.path.insert(0, '/work'); "
                 "sys.path.insert(0, '/work/agibot/A3'); "
                 "from common import logsafe; logsafe.install(check_fd=False); "
                 "from direction_card import _direction_subprocess; "
                 f"_direction_subprocess({self._namespace!r}, {self._host!r}, "
                 f"{self._user!r}, None, {self._device!r})"],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                env={**os.environ, _PASSWORD_ENV: self._password},
                **_spawn_kwargs())
            self._proc = proc
            ready_event = threading.Event()
            ready = [False]

            def forward():
                for line in proc.stdout:
                    message = line.decode(errors="replace").rstrip()
                    if message == _READY_LINE:
                        ready[0] = True
                        ready_event.set()
                    elif message.startswith("{"):
                        try:
                            self._on_worker_event(json.loads(message))
                        except ValueError:
                            print(f"[direction] unparsable worker line: {message}", flush=True)
                    else:
                        print(message, flush=True)
                ready_event.set()
                exit_code = proc.poll()
                if exit_code is not None:
                    with self._process_lock:
                        if self._proc is proc:
                            print(f"[direction] worker exited unexpectedly ({exit_code})", flush=True)
                            self._proc = None
                            self._last_direction = None
                            self._last_direction_time = 0.0
                            self._publish_observation({"state": "no_event"})

            threading.Thread(target=forward, daemon=True,
                             name="a3-sound-direction-forward").start()
            if (not ready_event.wait(timeout=20) or not ready[0]
                    or proc.poll() is not None):
                self.stop()
                return False
            return True

    def stop(self) -> None:
        with self._process_lock:
            process, self._proc = self._proc, None
            if process is not None:
                # Kills the process group, so the `ssh`/`arecord` this worker
                # started is released with it -- see _terminate.
                _terminate(process)
            self._last_direction = None
            self._last_direction_time = 0.0
            self._publish_observation({"state": "no_event"})

    # ---- configuration ------------------------------------------------

    def _set_parameters(self, changes: dict | None) -> dict:
        with self._process_lock:
            previous_parameters = load_parameters()
            try:
                previous_settings = SETTINGS_PATH.read_bytes()
            except FileNotFoundError:
                previous_settings = None
            except OSError as exc:
                return {"state": "error", "message": str(exc)}
            if changes is not None:
                changes = {key: value for key, value in changes.items()
                           if key not in ("_tool_name", "action")}
                if any(key not in DEFAULT_PARAMETERS for key in changes):
                    return {"state": "invalid_parameters"}
                changes = {key: value for key, value in changes.items()
                           if value is not None and value != ""}
                if "sensitivity" in changes:
                    changes["sensitivity"] = _normalize_sensitivity(changes["sensitivity"])
                if not changes or any(not _valid_parameter(key, value)
                                      for key, value in changes.items()):
                    return {"state": "invalid_parameters"}
                parameters = {**previous_parameters, **changes}
            else:
                parameters = DEFAULT_PARAMETERS.copy()
            running = self._proc is not None and self._proc.poll() is None
            # 先原子写盘、再重启 worker：写失败（ENOSPC/权限等）时 worker 与
            # 旧设置原样保留，不能先杀掉 worker 再拿旧文件重启、还宣称配置成功。
            try:
                SETTINGS_PATH.parent.mkdir(parents=True, exist_ok=True)
                temporary = SETTINGS_PATH.with_suffix(".tmp")
                temporary.write_text(json.dumps(parameters))
                temporary.replace(SETTINGS_PATH)
            except OSError as exc:
                return {"state": "error", "message": str(exc),
                        "parameters": previous_parameters,
                        "file_parameters": previous_parameters,
                        "running_parameters": previous_parameters if running else None}

            def restore_settings():
                if previous_settings is None:
                    SETTINGS_PATH.unlink(missing_ok=True)
                else:
                    temporary.write_bytes(previous_settings)
                    temporary.replace(SETTINGS_PATH)

            if running:
                try:
                    self.stop()
                except subprocess.TimeoutExpired:
                    message = "direction subprocess did not exit after kill"
                    try:
                        restore_settings()
                    except OSError as exc:
                        message += f"; settings recovery failed: {exc}"
                    file_parameters = load_parameters()
                    still_running = self._proc is not None and self._proc.poll() is None
                    return {"state": "error", "message": message,
                            "parameters": file_parameters,
                            "file_parameters": file_parameters,
                            "running_parameters": previous_parameters if still_running else None}
                try:
                    if not self.start():
                        raise RuntimeError("direction restart failed to initialize")
                except Exception as exc:
                    try:
                        restore_settings()
                        restored = self.start()
                    except Exception as restore_exc:
                        return {"state": "error",
                                "message": f"direction restart failed: {exc}; recovery failed: {restore_exc}",
                                "parameters": load_parameters(),
                                "file_parameters": load_parameters(),
                                "running_parameters": None}
                    return {"state": "error", "message": f"direction restart failed: {exc}",
                            "parameters": load_parameters(),
                            "file_parameters": load_parameters(),
                            "running_parameters": previous_parameters if restored else None}
            return {"state": "configured", "parameters": parameters}

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action not in ("start", "stop", "info", "config"):
            return None
        if action == "start":
            # 与其他 sensor 卡一致：纯状态应答，永不 spawn。spawn 只在
            # plugin.start()（driver boot 或配置保存重启）发生。
            with self._process_lock:
                running = self._proc is not None and self._proc.poll() is None
            if running:
                return {"state": "running", "topic_out": self.get_tool()["topic_out"]}
            if not load_calibration():
                return {"state": "unavailable",
                        "message": "sound direction calibration is missing or invalid"}
            if not self._password:
                return {"state": "unavailable",
                        "message": "ssh_password is not configured"}
            return {"state": "idle", "topic_out": self.get_tool()["topic_out"]}
        if action == "stop":
            # 状态回复，不杀 worker：停止智能控制不应中断传感器流。
            return {"state": "idle"}
        if action == "info":
            calibration = load_calibration()
            with self._process_lock:
                running = self._proc is not None and self._proc.poll() is None
                if not running:
                    self._last_direction = None
                    self._last_direction_time = 0.0
                direction = self._last_direction
                age = time.monotonic() - self._last_direction_time
            observation = ({"state": "no_event"} if direction is None else
                           {"state": "stale"} if age >= 2 else
                           {**direction, "age_ms": round(age * 1000)})
            result = {"state": "unavailable" if not calibration or not self._password else
                      "running" if running else "idle",
                      "sound_direction": observation,
                      "parameters": load_parameters(),
                      "calibrated_directions": [key for key in ("front", "right")
                                                if key in calibration],
                      "capture": {"host": self._host, "user": self._user,
                                  "device": self._device}}
            if not self._password:
                result["message"] = "ssh_password is not configured"
            result["topic_out"] = self.get_tool()["topic_out"]
            return result
        if action == "config":
            return self._set_parameters(args)
        return None

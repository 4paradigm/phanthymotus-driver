"""Shared CycloneDDS Domain 211 chassis publisher and base arbitration for Q5.

Both ``base_drive`` (discrete call-shaped commands) and ``loco_servo``
(continuous ``motus.control/1`` twist stream) drive the same Q5 chassis topic
``/wr1_base_drive_controller/cmd_vel`` (``geometry_msgs/TwistStamped`` with
empty ``frame_id`` and zero ROS timestamp at 10 Hz).

Sharing one subprocess and one transport object ensures:
  * Only one CycloneDDS publisher ever writes ``/wr1_base_drive_controller/cmd_vel``.
  * Explicit human/LLM commands on ``base_drive`` always preempt ``loco_servo``.
  * Continuous servo commands carry a bounded lease so a crashed parent still
    triggers automatic zero-velocity braking inside the subprocess.
"""

from __future__ import annotations

import math
import multiprocessing as mp
import os
import queue
import sys
import threading
import time

try:
    import rclpy as _rclpy  # Verify availability before spawning the publisher process.
    _HAS_RCLPY = True
except Exception:
    _HAS_RCLPY = False

TOPIC = "/wr1_base_drive_controller/cmd_vel"
# Single source of truth for Q5 chassis deployment guardrails and transport
# defaults, shared by both base_drive and loco_servo.
MAX_LINEAR_X_MPS = 0.50
MAX_ANGULAR_Z_RADPS = math.radians(45.0)
DEFAULT_PUBLISH_RATE_HZ = 10.0
DEFAULT_STOP_REPETITIONS = 3
DEFAULT_FRAME_ID = ""


class _CommandScheduler:
    """Apply ordered drive commands without losing a stop behind a move."""

    def __init__(self, publish_rate: float, stop_repetitions: int):
        self._period_s = 1.0 / publish_rate
        self._stop_repetitions = stop_repetitions
        self._active = None
        self._stop_remaining = 0
        self._next_publish_at = 0.0

    def accept(self, command: dict, now: float):
        kind = command.get("kind") if isinstance(command, dict) else None
        if kind == "stop":
            self._active = None
            self._stop_remaining = self._stop_repetitions
            self._next_publish_at = now
        elif kind == "move":
            duration_s = float(command.get("duration_s", 1.0))
            self._active = {
                "linear_x": float(command.get("linear_x", 0.0)),
                "angular_z": float(command.get("angular_z", 0.0)),
                "deadline": None if duration_s == -1.0 else now + duration_s,
            }
            self._stop_remaining = 0
            self._next_publish_at = now

    def next_output(self, now: float):
        if now < self._next_publish_at:
            return None
        if self._active is not None:
            if self._active["deadline"] is None or now < self._active["deadline"]:
                self._next_publish_at = now + self._period_s
                return self._active["linear_x"], self._active["angular_z"]
            self._active = None
            self._stop_remaining = self._stop_repetitions
        if self._stop_remaining:
            self._stop_remaining -= 1
            self._next_publish_at = now + self._period_s
            return 0.0, 0.0
        return None


class _SubprocDriver:
    """Spawn one CycloneDDS Domain 211 subprocess and send it commands via a Queue."""

    def __init__(
        self,
        publish_rate: float = DEFAULT_PUBLISH_RATE_HZ,
        stop_repetitions: int = DEFAULT_STOP_REPETITIONS,
        frame_id: str = DEFAULT_FRAME_ID,
        enabled: bool = True,
    ):
        self._ctx = mp.get_context("spawn")
        self._cmd_q = self._ctx.Queue()
        self._ready = self._ctx.Event()
        self._publish_rate = float(publish_rate)
        self._stop_repetitions = int(stop_repetitions)
        self._frame_id = str(frame_id)
        self._enabled = bool(enabled)
        self._proc = None
        self._lock = threading.Lock()

    def start(self) -> bool:
        """Spawn the publisher and wait until its ROS endpoint exists."""
        if not self._enabled or not _HAS_RCLPY:
            return False
        with self._lock:
            if self._proc is not None and self._proc.is_alive():
                return self._ready.is_set()
            self._ready.clear()
            self._proc = self._ctx.Process(
                target=_subproc_main,
                args=(
                    self._cmd_q,
                    self._ready,
                    self._publish_rate,
                    self._stop_repetitions,
                    self._frame_id,
                ),
                name="q5_base_drive_subproc",
                daemon=True,
            )
            self._proc.start()
            print(f"[base_transport] subproc started -> pid={self._proc.pid}", flush=True)
        if self._ready.wait(timeout=5.0):
            return True
        with self._lock:
            if self._proc is not None and self._proc.is_alive():
                self._proc.terminate()
                self._proc.join(timeout=1.0)
        return False

    def move(self, linear_x: float, angular_z: float, duration_s: float) -> bool:
        if not self.start():
            return False
        self._cmd_q.put_nowait({
            "kind": "move",
            "linear_x": float(linear_x),
            "angular_z": float(angular_z),
            "duration_s": float(duration_s),
        })
        return True

    def stop(self) -> bool:
        if not self.start():
            return False
        try:
            self._cmd_q.put_nowait({"kind": "stop"})
        except Exception:
            return False
        return True

    def get_status(self) -> dict:
        return {
            "subproc_alive": self._proc.is_alive() if self._proc else False,
            "subproc_pid": self._proc.pid if self._proc else None,
            "publisher_ready": self._ready.is_set(),
        }


def _subproc_main(
    cmd_q: mp.Queue,
    ready: mp.Event,
    publish_rate: float,
    stop_repetitions: int,
    frame_id: str,
):
    """Subprocess entry — CycloneDDS + Domain 211, publishes TwistStamped."""
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except ImportError as exc:
        sys.stderr.write(
            f"[base_transport] logsafe unavailable ({exc}); stdout unprotected\n"
        )

    os.environ["ROS_DOMAIN_ID"] = "211"
    os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    os.environ.pop("FASTDDS_BUILTIN_TRANSPORTS", None)
    os.environ.setdefault("PYTHONUNBUFFERED", "1")

    import signal

    import rclpy
    import rclpy.executors
    from geometry_msgs.msg import TwistStamped
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

    rclpy.init()
    node = Node("q5_base_drive_subproc")
    pub = node.create_publisher(
        TwistStamped,
        TOPIC,
        QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        ),
    )
    ready.set()

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)

    running = True

    def _handle_sig(signum, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, _handle_sig)
    signal.signal(signal.SIGINT, _handle_sig)

    last_log = time.time()

    def _publish(linear_x: float, angular_z: float):
        msg = TwistStamped()
        # This Q5 controller rejects host-clock-stamped direct commands; its
        # vendor CLI accepts the ROS zero timestamp and applies receipt time.
        msg.header.frame_id = frame_id
        msg.twist.linear.x = linear_x
        msg.twist.angular.z = angular_z
        pub.publish(msg)

    scheduler = _CommandScheduler(publish_rate, stop_repetitions)

    while running:
        now = time.monotonic()
        # Apply every queued command in arrival order before publishing. This
        # makes move(-1) followed by stop resolve to zero velocity immediately.
        try:
            while True:
                scheduler.accept(cmd_q.get_nowait(), now)
        except queue.Empty:
            pass
        output = scheduler.next_output(now)
        if output is not None:
            _publish(*output)

        now = time.time()
        if now - last_log >= 10.0:
            last_log = now
            node.get_logger().info("base_drive_subproc health OK")

        executor.spin_once(timeout_sec=0.005)

    for _ in range(stop_repetitions):
        _publish(0.0, 0.0)
        time.sleep(1.0 / publish_rate)

    node.destroy_node()
    rclpy.shutdown()


class BaseTransport:
    """Shared Q5 chassis command transport plus base_drive <-> loco_servo arbitration."""

    def __init__(
        self,
        publish_rate: float = DEFAULT_PUBLISH_RATE_HZ,
        stop_repetitions: int = DEFAULT_STOP_REPETITIONS,
        frame_id: str = DEFAULT_FRAME_ID,
        max_linear_x_mps: float = MAX_LINEAR_X_MPS,
        max_angular_z_radps: float = MAX_ANGULAR_Z_RADPS,
        enabled: bool = True,
        driver=None,
    ):
        self.publish_rate = float(publish_rate)
        self.stop_repetitions = int(stop_repetitions)
        self.frame_id = str(frame_id)
        self.max_linear_x_mps = float(max_linear_x_mps)
        self.max_angular_z_radps = float(max_angular_z_radps)
        self._driver = driver if driver is not None else _SubprocDriver(
            publish_rate=self.publish_rate,
            stop_repetitions=self.stop_repetitions,
            frame_id=self.frame_id,
            enabled=enabled,
        )
        self._io_lock = threading.Lock()
        self._peer_lock = threading.Lock()
        self._base_drive = None
        self._servo = None

    def register_base_drive(self, plugin) -> None:
        with self._peer_lock:
            self._base_drive = plugin

    def register_servo(self, plugin) -> None:
        with self._peer_lock:
            self._servo = plugin

    def base_drive_active(self) -> bool:
        with self._peer_lock:
            plugin = self._base_drive
        if plugin is None:
            return False
        checker = getattr(plugin, "is_moving", None)
        return bool(checker()) if callable(checker) else False

    def pause_servo_for_explicit(self, reason: str = "", *, brake: bool = True) -> bool:
        """Pause a running loco_servo before an explicit base_drive action."""
        with self._peer_lock:
            servo = self._servo
        if servo is None:
            return False
        pauser = getattr(servo, "pause_for_explicit_command", None)
        if not callable(pauser):
            return False
        try:
            return bool(pauser(reason, brake=brake))
        except TypeError:
            return bool(pauser(reason))

    def start(self) -> bool:
        with self._io_lock:
            return bool(self._driver.start())

    def move(self, linear_x: float, angular_z: float, duration_s: float) -> bool:
        with self._io_lock:
            return bool(self._driver.move(linear_x, angular_z, duration_s))

    def stream_velocity(self, linear_x: float, angular_z: float, lease_s: float) -> bool:
        """Send one bounded-lease continuous velocity command to Q5."""
        if (isinstance(lease_s, bool) or not isinstance(lease_s, (int, float))
                or not math.isfinite(lease_s) or lease_s <= 0.0):
            raise ValueError("stream_velocity requires a positive finite lease_s")
        with self._io_lock:
            return bool(self._driver.move(linear_x, angular_z, float(lease_s)))

    def stop(self) -> bool:
        with self._io_lock:
            return bool(self._driver.stop())

    def get_status(self) -> dict:
        return dict(self._driver.get_status())


def configure_transport(
    client,
    bundle_cfg: dict | None,
    *,
    enabled: bool = True,
) -> BaseTransport:
    """Create and attach the bundle-shared BaseTransport from bundle config.

    Called once by ``main.py`` before plugin construction so transport settings
    (rate, stop burst, frame_id, deployment ceilings) never depend on plugin
    ordering or whether ``base_drive`` is enabled.
    """
    cfg = bundle_cfg if isinstance(bundle_cfg, dict) else {}
    plugins = cfg.get("plugins") if isinstance(cfg.get("plugins"), dict) else {}
    base_cfg = plugins.get("base_drive") if isinstance(plugins.get("base_drive"), dict) else {}

    transport = BaseTransport(
        publish_rate=float(base_cfg.get("publish_rate_hz", DEFAULT_PUBLISH_RATE_HZ)),
        stop_repetitions=int(base_cfg.get("stop_repetitions", DEFAULT_STOP_REPETITIONS)),
        frame_id=str(base_cfg.get("frame_id", DEFAULT_FRAME_ID)),
        max_linear_x_mps=float(base_cfg.get("max_linear_x_mps", MAX_LINEAR_X_MPS)),
        max_angular_z_radps=float(base_cfg.get("max_angular_z_radps", MAX_ANGULAR_Z_RADPS)),
        enabled=enabled,
    )
    try:
        setattr(client, "_q5_base_transport", transport)
    except Exception:
        pass
    return transport


def get_transport(
    client,
    *,
    publish_rate: float = DEFAULT_PUBLISH_RATE_HZ,
    stop_repetitions: int = DEFAULT_STOP_REPETITIONS,
    frame_id: str = DEFAULT_FRAME_ID,
    max_linear_x_mps: float = MAX_LINEAR_X_MPS,
    max_angular_z_radps: float = MAX_ANGULAR_Z_RADPS,
    enabled: bool = True,
) -> BaseTransport:
    """Return the bundle-shared BaseTransport attached to ``client``."""
    transport = getattr(client, "_q5_base_transport", None)
    if transport is None:
        transport = BaseTransport(
            publish_rate=publish_rate,
            stop_repetitions=stop_repetitions,
            frame_id=frame_id,
            max_linear_x_mps=max_linear_x_mps,
            max_angular_z_radps=max_angular_z_radps,
            enabled=enabled,
        )
        try:
            setattr(client, "_q5_base_transport", transport)
        except Exception:
            pass
    return transport

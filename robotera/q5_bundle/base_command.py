"""Shared Q5 base publisher (`/wr1_base_drive_controller/cmd_vel`) and owner lease.

Bundle-level module (like `body_command.py`) so `base_drive`,
`loco_relative_move`, and `loco_servo` share one CycloneDDS publisher
subprocess and one arbitrating lease without any card importing another.
`Q5Bundle` builds the router once and passes it to each card's
`make_plugin(..., router=router)`.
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
MAX_LINEAR_X_MPS = 0.50
MAX_ANGULAR_Z_RADPS = math.radians(45.0)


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
            was_active = self._active is not None
            self._active = {
                "linear_x": float(command.get("linear_x", 0.0)),
                "angular_z": float(command.get("angular_z", 0.0)),
                "deadline": None if duration_s == -1.0 else now + duration_s,
            }
            self._stop_remaining = 0
            if not was_active:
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


# ── Subprocess launcher (CycloneDDS only — publishes TwistStamped) ───────────

class _SubprocDriver:
    """Spawn a CycloneDDS subprocess and send it commands via a Queue."""

    def __init__(self, publish_rate: float, stop_repetitions: int, frame_id: str, enabled: bool = True):
        self._ctx = mp.get_context("spawn")
        self._cmd_q = self._ctx.Queue()
        self._ready = self._ctx.Event()
        self._publish_rate = publish_rate
        self._stop_repetitions = stop_repetitions
        self._frame_id = frame_id
        self._enabled = enabled
        self._proc = None
        self._lock = threading.Lock()

    def start(self, timeout_s: float = 5.0):
        """Spawn the publisher and wait until its ROS endpoint exists."""
        if not self._enabled or not _HAS_RCLPY:
            return False
        with self._lock:
            if self._proc is not None and self._proc.is_alive():
                return self._ready.is_set()
            self._ready.clear()
            self._proc = self._ctx.Process(
                target=_subproc_main,
                args=(self._cmd_q, self._ready, self._publish_rate, self._stop_repetitions, self._frame_id),
                name="q5_base_drive_subproc", daemon=True,
            )
            self._proc.start()
            print(f"[base_drive] subproc started → pid={self._proc.pid}", flush=True)
        if self._ready.wait(timeout=timeout_s):
            return True
        with self._lock:
            if self._proc is not None and self._proc.is_alive():
                self._proc.terminate()
                self._proc.join(timeout=1.0)
        return False

    def move(self, linear_x: float, angular_z: float, duration_s: float):
        if not self.start():
            return False
        self._cmd_q.put_nowait({
            "kind": "move",
            "linear_x": linear_x,
            "angular_z": angular_z,
            "duration_s": duration_s,
        })
        return True

    def stop(self):
        with self._lock:
            alive = self._proc is not None and self._proc.is_alive()
            ready = self._ready.is_set()
        if not (alive and ready):
            # Bound respawn wait so stop_move / on_interrupt_motion stays responsive.
            if not self.start(timeout_s=1.0):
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


def _subproc_main(cmd_q: mp.Queue, ready: mp.Event, publish_rate: float, stop_repetitions: int,
                  frame_id: str):
    """Subprocess entry — CycloneDDS + Domain 211, publishes TwistStamped."""
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except ImportError as exc:
        sys.stderr.write(
            f"[base_command] logsafe unavailable ({exc}); stdout unprotected\n"
        )

    os.environ["ROS_DOMAIN_ID"] = "211"
    os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    os.environ.pop("FASTDDS_BUILTIN_TRANSPORTS", None)
    os.environ.setdefault("PYTHONUNBUFFERED", "1")

    import signal

    import rclpy
    import rclpy.executors
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import TwistStamped

    rclpy.init()
    node = Node("q5_base_drive_subproc")
    pub = node.create_publisher(
        TwistStamped, "/wr1_base_drive_controller/cmd_vel",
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

        # Health log every 10s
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


class BaseCommandRouter:
    """Single CycloneDDS `/wr1_base_drive_controller/cmd_vel` publisher + owner lease.

    Shared across `base_drive`, `loco_relative_move`, and `loco_servo`
    (matching `body_command.py`) so no two cards ever spawn competing
    TwistStamped publishers or fight over the chassis.
    """

    def __init__(
        self,
        publish_rate: float,
        stop_repetitions: int,
        frame_id: str,
        enabled: bool,
        *,
        max_linear_x_mps: float = MAX_LINEAR_X_MPS,
        max_angular_z_radps: float = MAX_ANGULAR_Z_RADPS,
        driver=None,
    ):
        self.publish_rate = float(publish_rate)
        self.stop_repetitions = int(stop_repetitions)
        self.frame_id = str(frame_id)
        self.max_linear_x_mps = float(max_linear_x_mps)
        self.max_angular_z_radps = float(max_angular_z_radps)
        self.driver = driver if driver is not None else _SubprocDriver(
            self.publish_rate, self.stop_repetitions, self.frame_id, enabled=enabled,
        )
        self._lock = threading.Lock()
        self._owner: str | None = None
        self._cancel_callbacks: dict[str, object] = {}
        self._servo = None

    def register_cancel(self, owner: str, callback) -> None:
        with self._lock:
            self._cancel_callbacks[owner] = callback

    def register_servo(self, plugin) -> None:
        """Register the continuous `loco_servo` peer that yields to explicit cards."""
        with self._lock:
            self._servo = plugin

    def active_owner(self) -> str | None:
        with self._lock:
            return self._owner

    def explicit_owner_active(self) -> bool:
        """True while a discrete base card (`base_drive` / `loco_relative_move`) owns the base."""
        with self._lock:
            return self._owner not in (None, "loco_servo")

    def pause_servo_for_explicit(self, reason: str = "", *, brake: bool = True) -> bool:
        """Pause a running `loco_servo` stream before explicit chassis control."""
        with self._lock:
            servo = self._servo
        if servo is None:
            return False
        pauser = getattr(servo, "pause_for_explicit_command", None)
        return bool(pauser(reason, brake=brake)) if callable(pauser) else False

    def acquire(self, owner: str, *, brake_servo: bool = True) -> tuple[bool, str | None]:
        with self._lock:
            if self._owner not in (None, owner):
                return False, self._owner
            self._owner = owner
            servo = self._servo if owner != "loco_servo" else None
        if servo is not None:
            pauser = getattr(servo, "pause_for_explicit_command", None)
            if callable(pauser):
                pauser(f"{owner}.acquire", brake=brake_servo)
        return True, None

    def release(self, owner: str) -> None:
        servo = None
        with self._lock:
            if self._owner == owner:
                self._owner = None
                if owner != "loco_servo":
                    servo = self._servo
        if servo is not None:
            notifier = getattr(servo, "on_explicit_owner_released", None)
            if callable(notifier):
                notifier(owner)

    def cancel_other(self, caller: str) -> str | None:
        with self._lock:
            other = self._owner if self._owner not in (None, caller) else None
            cb = self._cancel_callbacks.get(other) if other else None
        if callable(cb):
            cb()
        paused_servo = False
        if caller != "loco_servo":
            paused_servo = self.pause_servo_for_explicit(f"{caller}.cancel", brake=True)
        return other or ("loco_servo" if paused_servo else None)

    # _SubprocDriver serializes lifecycle start internally and pushes commands
    # onto a thread-safe multiprocessing.Queue ordered by the child scheduler,
    # so callers (both direct self._driver and router methods) need no extra IO lock.
    def start(self) -> bool:
        return bool(self.driver.start())

    def move(self, linear_x: float, angular_z: float, duration_s: float) -> bool:
        return bool(self.driver.move(linear_x, angular_z, duration_s))

    def stream_velocity(self, linear_x: float, angular_z: float, lease_s: float) -> bool:
        """Send one bounded-lease continuous velocity command to Q5."""
        if (isinstance(lease_s, bool) or not isinstance(lease_s, (int, float))
                or not math.isfinite(lease_s) or lease_s <= 0.0):
            raise ValueError("stream_velocity requires a positive finite lease_s")
        return bool(self.driver.move(float(linear_x), float(angular_z), float(lease_s)))

    def stop(self) -> bool:
        return bool(self.driver.stop())

    def get_status(self) -> dict:
        return dict(self.driver.get_status())


def create_base_router(
    executor,
    *,
    publish_rate: float | None = None,
    stop_repetitions: int | None = None,
    frame_id: str | None = None,
    max_linear_x_mps: float | None = None,
    max_angular_z_radps: float | None = None,
    driver=None,
) -> BaseCommandRouter:
    """Build the bundle's single base router; the bundle hands it to all base cards."""
    return BaseCommandRouter(
        publish_rate=10.0 if publish_rate is None else float(publish_rate),
        stop_repetitions=3 if stop_repetitions is None else int(stop_repetitions),
        frame_id="" if frame_id is None else str(frame_id),
        enabled=executor is not None,
        max_linear_x_mps=MAX_LINEAR_X_MPS if max_linear_x_mps is None else float(max_linear_x_mps),
        max_angular_z_radps=(
            MAX_ANGULAR_Z_RADPS if max_angular_z_radps is None else float(max_angular_z_radps)
        ),
        driver=driver,
    )


def warn_on_mismatch(
    router: BaseCommandRouter,
    *,
    publish_rate: float | None = None,
    stop_repetitions: int | None = None,
    frame_id: str | None = None,
) -> None:
    """Log (not raise) when a card's own overrides disagree with the shared router."""
    if publish_rate is not None and abs(float(publish_rate) - router.publish_rate) > 1e-6:
        print(
            f"[base_command] WARNING: shared Q5 base router publish_rate mismatch: "
            f"keeping existing={router.publish_rate}, ignoring requested={float(publish_rate)}",
            flush=True,
        )
    if stop_repetitions is not None and int(stop_repetitions) != router.stop_repetitions:
        print(
            f"[base_command] WARNING: shared Q5 base router stop_repetitions mismatch: "
            f"keeping existing={router.stop_repetitions}, ignoring requested={int(stop_repetitions)}",
            flush=True,
        )
    if frame_id is not None and str(frame_id) != router.frame_id:
        print(
            f"[base_command] WARNING: shared Q5 base router frame_id mismatch: "
            f"keeping existing={router.frame_id!r}, ignoring requested={str(frame_id)!r}",
            flush=True,
        )

"""UniX AI Panther 16-DoF arms-only ``motus.control/1`` joint-position servo card
for ActuCore ``ik`` + ``armnavi``:

* Only the two 8-axis arms are owned (``arm_l`` / ``arm_r``); the OmniPicker
  grippers stay free for ``eef_grasp``.
* Commands arrive on domain 42 (FastDDS, isolated receiver process) and are
  written to Panther's active ``dual_arm_forward_position_controller`` on
  domain 0 (CycloneDDS), gated by ``common.control.ControlSink``.
* Declares a latched URDF topic (``urdf_topic``) on domain 42 so ``ik`` can
  fetch Panther's kinematic model over DDS.
* Inert until MCP ``start``; defaults to ``dry_run: true`` (fail-closed).
"""

from __future__ import annotations

import copy
import math
import multiprocessing as mp
import os
import queue
import re
import threading
import time
from pathlib import Path

from base_servo import _receive
from common.control import ControlSink, LatchedUrdfPublisher, Verdict, parse_descriptor
from contracts import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS, finite_number, intersect_joint_limits

INPUT_TOPIC = "/actucore/ik/cmd"
ALL_JOINTS = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
DOF = len(ALL_JOINTS)  # 16
LEFT_ARM = slice(0, 8)
RIGHT_ARM = slice(8, 16)

FRAME = "base_link"
LEFT_TIP_LINK = "link_lf"
RIGHT_TIP_LINK = "link_rf"

FORWARD = "dual_arm_forward_position_controller"
JTC = (
    "left_arm_joint_trajectory_position_controller",
    "right_arm_joint_trajectory_position_controller",
)

ARM_SPEED_RANGE = (0.10, math.radians(45.0))
DEFAULT_ARM_SPEED = math.radians(20.0)
DEFAULT_EXPECTED_HZ = 30.0
MAX_HZ = 50.0
OUTPUT_HZ = 50.0
WATCHDOG_MS = 200
MAX_OBS_AGE_MS = 300
MAX_TTL_MS = 500
FUTURE_TOLERANCE_MS = 50
MAX_ACCEL_RAD_S2 = 3.0
START_LIMIT_TOL_RAD = 0.12

_URDF_PATH = Path(__file__).resolve().parent / "resource" / "panther.urdf"


def _clamp(value, lo, hi):
    return min(hi, max(lo, value))


def _limits(device, *, require_live: bool = False) -> tuple[dict[str, tuple[float, float]], bool]:
    """Return the safe limit intersection, falling back to the bundled model for read-only info."""
    model = dict(getattr(device, "_model_joint_limits", {}) or {})
    live = dict(getattr(device, "_joint_limits", {}) or {})
    if live:
        try:
            return intersect_joint_limits(ALL_JOINTS, model, live), True
        except ValueError:
            if require_live:
                raise
    elif require_live:
        raise RuntimeError("live /robot_description limits are not available")
    missing = [name for name in ALL_JOINTS if name not in model]
    if missing:
        raise RuntimeError("bundled URDF has no limits for: " + ", ".join(missing))
    return {name: model[name] for name in ALL_JOINTS}, False


def build_descriptor(
    limits: dict[str, tuple[float, float]],
    *,
    expected_hz: float = DEFAULT_EXPECTED_HZ,
    arm_speed: float = DEFAULT_ARM_SPEED,
    urdf_topic: str = "",
) -> dict:
    """Build and validate Panther's 16-DoF arms-only ``motus.control/1`` descriptor."""
    lower = [float(limits[name][0]) for name in ALL_JOINTS]
    upper = [float(limits[name][1]) for name in ALL_JOINTS]
    max_vel = [float(arm_speed)] * DOF
    period = max(1, math.floor(1000.0 / float(expected_hz))) / 1000.0
    max_delta = [math.floor(v * period * 1_000_000.0) / 1_000_000.0 for v in max_vel]

    raw = {
        "control_interface": "motus.control/1",
        "mode": "joint_position",
        "dof": DOF,
        "joint_names": list(ALL_JOINTS),
        "units": {"angle": "rad", "time": "s"},
        "frame": FRAME,
        "limits": {
            "lower": lower,
            "upper": upper,
            "max_velocity": max_vel,
            "max_delta_per_step": max_delta,
        },
        "groups": [
            {
                "name": "arm_l",
                "offset": 0,
                "count": 8,
                "unit": "rad",
                "resource": "arm_l",
                "tip_link": LEFT_TIP_LINK,
            },
            {
                "name": "arm_r",
                "offset": 8,
                "count": 8,
                "unit": "rad",
                "resource": "arm_r",
                "tip_link": RIGHT_TIP_LINK,
            },
        ],
        "rate": {
            "expected_hz": float(expected_hz),
            "max_hz": MAX_HZ,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
            "max_command_ttl_ms": MAX_TTL_MS,
        },
        # Panther does not expose wrist force/torque sensors to this card.
        "force_torque": None,
    }
    if urdf_topic:
        raw["urdf_topic"] = str(urdf_topic)
    parse_descriptor(raw)
    return raw


class Limiter:
    """Critically damped, velocity/acceleration bounded tracking starting at measured q."""

    def __init__(self, measured, descriptor, speed, accel):
        self.q = list(measured)
        self.v = [0.0] * len(self.q)
        self.limits = tuple((descriptor.lower[i], descriptor.upper[i]) for i in range(descriptor.dof))
        self.speed = float(speed)
        self.accel = float(accel)

    def hold(self):
        self.v = [0.0] * len(self.q)

    def step(self, target, elapsed):
        dt = _clamp(float(elapsed), 0.0, 1.0 / OUTPUT_HZ)
        if dt <= 0.0:
            return self.q
        for i, (goal, (lo, hi)) in enumerate(zip(target, self.limits)):
            error = goal - self.q[i]
            a = _clamp(36.0 * error - 12.0 * self.v[i], -self.accel, self.accel)
            self.v[i] = _clamp(self.v[i] + a * dt, -self.speed, self.speed)
            self.q[i] = _clamp(self.q[i] + self.v[i] * dt, lo, hi)
        return self.q


def _publish_urdf_process(topic, urdf_path, profile, domain, ready, closing, published):
    """Domain-42 latched URDF publisher process (FastDDS, isolated from domain 0)."""
    try:
        from common import logsafe

        logsafe.install(check_fd=False)
    except Exception:
        pass
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    import rclpy
    from rclpy.node import Node

    rclpy.init(domain_id=domain)
    node = Node("panther_arm_servo_urdf", enable_rosout=False, start_parameter_services=False)
    pub = LatchedUrdfPublisher(topic, urdf_path=urdf_path)
    try:
        while not closing.is_set():
            ok = pub.republish_if_stale(node, interval_s=5.0)
            published.value = bool(ok)
            if ok:
                ready.set()
            closing.wait(1.0)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class ArmServoPlugin:
    """Panther 16-DoF dual-arm streaming control card for ActuCore ``ik`` + ``armnavi``."""

    PREFIX = "arm_servo"

    def __init__(self, device, config=None, namespace=""):
        self.device = device
        self._lock = getattr(device, "_arm_lock", None)
        if self._lock is None:
            self._lock = threading.RLock()
        self._ns = str(namespace or "").strip("/")
        cfg = dict(config or {})

        dry_run = cfg.get("dry_run", True)
        if type(dry_run) is not bool:
            raise ValueError("arm_servo.dry_run must be boolean")
        expected_hz = float(cfg.get("expected_hz", DEFAULT_EXPECTED_HZ))
        if not math.isfinite(expected_hz) or not 0.0 < expected_hz <= MAX_HZ:
            raise ValueError(f"arm_servo.expected_hz must be in (0, {MAX_HZ:g}], got {expected_hz!r}")
        arm_speed = float(cfg.get("arm_speed", DEFAULT_ARM_SPEED))
        if not math.isfinite(arm_speed) or not ARM_SPEED_RANGE[0] <= arm_speed <= ARM_SPEED_RANGE[1]:
            raise ValueError(
                f"arm_servo.arm_speed must be in [{ARM_SPEED_RANGE[0]}, {ARM_SPEED_RANGE[1]:.4f}] rad/s, "
                f"got {arm_speed!r}"
            )
        accel = finite_number(cfg.get("max_accel_rad_s2", MAX_ACCEL_RAD_S2), "max_accel_rad_s2")
        if not 0.0 < accel <= 10.0:
            raise ValueError("arm_servo.max_accel_rad_s2 must be in (0, 10]")

        self._dry_run = dry_run
        self._expected_hz = expected_hz
        self._arm_speed = arm_speed
        self._accel = accel
        self._urdf_topic = (
            f"/{self._ns}/panther/arm_servo/urdf" if self._ns else "/panther/arm_servo/urdf"
        )
        self._urdf_path = Path(cfg.get("urdf_path") or _URDF_PATH)
        self._urdf_process = None
        self._urdf_closing = None
        self._urdf_published = None

        self._running = False
        self._starting = False
        self._start_generation = 0
        self._paused = False
        self._holding = False
        self._target = None
        self._limiter = None
        self._sink = None
        self._input_topic = ""
        self._pending = None
        self._inbox = None
        self._process = None
        self._closing = None
        self._loop_closing = threading.Event()
        self._loop_thread = None
        self._last_step = time.monotonic()
        self._lease_until = 0.0
        self._session_started = 0.0
        self._needs_rebase = False
        self._controllers_owned = False
        self._restore = ()
        self._error = ""
        self._last_command = None
        self._last_outcome = None
        self._rejects = []
        self._applied = 0
        self._dry_run_applied = 0
        self._holds = 0
        self._last_values = None
        self._held_pose = None
        self._local_mode = False
        self._local_seq = 0

        self._descriptor_raw = None
        self._descriptor = None
        self._refresh_descriptor(verified=False)

    # ── descriptor / tool declaration ────────────────────────────────────────

    def _refresh_descriptor(self, *, verified: bool) -> None:
        limits, got_live = _limits(self.device, require_live=verified)
        raw = build_descriptor(
            limits,
            expected_hz=self._expected_hz,
            arm_speed=self._arm_speed,
            urdf_topic=self._urdf_topic,
        )
        self._descriptor_raw = raw
        self._descriptor = parse_descriptor(raw)

    def get_tool(self) -> dict:
        # Refresh from live limits when they have already arrived; before that
        # the bundled URDF limits are advertised provisionally.
        with self._lock:
            if not self._running:
                try:
                    self._refresh_descriptor(verified=False)
                except Exception:
                    pass
            descriptor = copy.deepcopy(self._descriptor_raw)
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "UniX AI Panther 16-DoF arms-only continuous joint servo (motus.control/1 "
                "joint_position). Owns only arm_l/arm_r so eef_grasp keeps the OmniPicker "
                "grippers; publishes a latched urdf_topic for ActuCore ik/armnavi."
            ),
            "topic_in": [
                {
                    "format": "control/joint",
                    "default_topic": INPUT_TOPIC,
                    "desc": (
                        "16 joint targets (rad): joint_la0..joint_la7, "
                        "joint_ra0..joint_ra7"
                    ),
                }
            ],
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "additionalProperties": False,
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "pause", "resume", "stop", "info", "config"],
                        "default": "info",
                    },
                    "input_topic": {
                        "type": "string",
                        "description": "Upstream control/joint topic (must start with '/')",
                    },
                    "input_topics": {
                        "type": "array",
                        "items": {"type": "string"},
                        "description": "Canvas-provided input topic list (first entry is used)",
                    },
                    "dry_run": {
                        "type": "boolean",
                        "description": "Validate every command but never drive the real arms",
                    },
                    "arm_speed": {
                        "type": "number",
                        "minimum": ARM_SPEED_RANGE[0],
                        "maximum": ARM_SPEED_RANGE[1],
                        "description": "Joint angular velocity ceiling in rad/s",
                    },
                },
                "x-is-dangerous": True,
                "x-resource": ["arm_l", "arm_r"],
                "x-hooks": {
                    "on_interrupt_all": {"action": "pause"},
                    "on_interrupt_motion": {"action": "pause"},
                },
                "x-action-params": {
                    "pause": {"params": [], "description": "Stop streaming and hold measured/current pose"},
                    "resume": {"params": [], "description": "Re-arm streaming from fresh measured joints"},
                    "info": {"params": [], "description": "Read state, descriptor, URDF status and sink counters"},
                },
            },
            "configSchema": {
                "type": "object",
                "additionalProperties": False,
                "properties": {
                    "dry_run": {"type": "boolean", "default": True, "scope": "instance"},
                    "arm_speed": {
                        "type": "number",
                        "default": DEFAULT_ARM_SPEED,
                        "minimum": ARM_SPEED_RANGE[0],
                        "maximum": ARM_SPEED_RANGE[1],
                        "description": "Joint angular velocity ceiling (rad/s)",
                        "scope": "instance",
                    },
                },
                "required": [],
            },
            "control_interface": descriptor,
        }

    # ── lifecycle hooks ──────────────────────────────────────────────────────

    def start(self):
        """Bundle lifecycle: publish the latched URDF only; never arm motion."""
        self._ensure_urdf_publisher()

    def stop(self):
        """Bundle shutdown hook."""
        result = self.dispatch("stop", {})
        self._stop_urdf_publisher()
        return result

    def _ensure_urdf_publisher(self):
        proc = self._urdf_process
        if proc is not None and proc.is_alive():
            return
        profile = "/opt/phanthy-motus/dds-local.xml"
        if not os.path.isfile(profile):
            self._error = f"URDF publisher not started: DDS profile missing ({profile})"
            return
        domain = int(os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", "42"))
        ctx = mp.get_context("spawn")
        closing = ctx.Event()
        ready = ctx.Event()
        published = ctx.Value("b", False)
        process = ctx.Process(
            target=_publish_urdf_process,
            args=(
                self._urdf_topic,
                str(self._urdf_path),
                profile,
                domain,
                ready,
                closing,
                published,
            ),
            daemon=True,
            name="panther_arm_servo_urdf",
        )
        try:
            process.start()
        except Exception as exc:
            self._error = f"urdf publisher start failed: {exc}"
            return
        self._urdf_process = process
        self._urdf_closing = closing
        self._urdf_published = published

    def _stop_urdf_publisher(self):
        closing, process = self._urdf_closing, self._urdf_process
        self._urdf_process = self._urdf_closing = self._urdf_published = None
        if closing is not None:
            try:
                closing.set()
            except Exception:
                pass
        if process is not None:
            try:
                process.join(timeout=2)
                if process.is_alive():
                    process.terminate()
                    process.join(timeout=2)
            except Exception:
                pass

    def _urdf_published_now(self) -> bool:
        value = self._urdf_published
        if value is not None:
            try:
                return bool(value.value)
            except Exception:
                pass
        return False

    # ── MCP dispatch ─────────────────────────────────────────────────────────

    def dispatch(self, action: str, args=None) -> dict:
        args = args or {}
        try:
            if action == "start":
                return self._start_stream(args)
            if action == "stop":
                return self._stop_stream()
            if action == "pause":
                return self._pause()
            if action == "resume":
                return self._resume()
            if action == "info":
                return self._info()
            if action == "config":
                return self._config(args)
            return {"state": "error", "error": f"Unknown action: {action}"}
        except Exception as exc:
            info = self._info()
            info.update({"state": "error", "error": f"{type(exc).__name__}: {exc}"})
            return info

    @staticmethod
    def _validate_motion_args(args):
        new_dry = None
        if "dry_run" in args and args["dry_run"] is not None:
            if type(args["dry_run"]) is not bool:
                return None, None, "dry_run must be boolean"
            new_dry = args["dry_run"]
        new_speed = None
        if "arm_speed" in args and args["arm_speed"] is not None:
            try:
                if type(args["arm_speed"]) is bool:
                    raise TypeError("bool")
                speed = float(args["arm_speed"])
            except (TypeError, ValueError):
                return None, None, f"invalid arm_speed: {args['arm_speed']!r}"
            if not math.isfinite(speed) or not ARM_SPEED_RANGE[0] <= speed <= ARM_SPEED_RANGE[1]:
                return (
                    None,
                    None,
                    f"arm_speed must be in [{ARM_SPEED_RANGE[0]}, {ARM_SPEED_RANGE[1]:.4f}] rad/s",
                )
            new_speed = speed
        return new_dry, new_speed, ""

    def _config(self, args: dict) -> dict:
        new_dry, new_speed, err = self._validate_motion_args(args)
        if err:
            return {"state": "error", "error": err}
        with self._lock:
            if self._running or self._paused or self._starting:
                return {"state": "error", "error": "stop arm_servo before changing configuration"}
            updated = {}
            if new_dry is not None:
                self._dry_run = new_dry
                updated["dry_run"] = new_dry
            if new_speed is not None:
                self._arm_speed = new_speed
                updated["arm_speed"] = new_speed
            self._refresh_descriptor(verified=False)
        return {"status": "ok", "updated": updated, **self._info()}

    def _check_conflict(self, *, allow_grasp_task: bool = False):
        dev = self.device
        if getattr(dev, "_arm_active", None) is not None:
            raise RuntimeError("arm_control motion is active")
        if getattr(dev, "_teleop_active", False) or getattr(dev, "_teleop_grippers_owned", False):
            raise RuntimeError("teleop_control is active")
        if not allow_grasp_task:
            task = getattr(dev, "_grasp_task", None)
            if task is not None and task.is_active():
                raise RuntimeError("grasp task is active; finish or stop it before starting arm_servo")

    def _start_stream(self, args: dict) -> dict:
        topic = str(args.get("input_topic") or "").strip()
        if not topic and isinstance(args.get("input_topics"), (list, tuple)) and args["input_topics"]:
            topic = str(args["input_topics"][0] or "").strip()
        topic = topic or INPUT_TOPIC
        if not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", topic):
            raise ValueError(f"input_topic must be an absolute ROS topic, got {topic!r}")

        arg_dry, arg_speed, err = self._validate_motion_args(args)
        if err:
            raise ValueError(err)

        with self._lock:
            if self._running:
                if topic != self._input_topic:
                    raise RuntimeError("arm_servo is running; stop before changing input_topic")
                if self._paused:
                    raise RuntimeError("arm_servo is paused; use resume or stop")
                if arg_dry is not None or arg_speed is not None:
                    raise RuntimeError("arm_servo is running; stop before changing configuration")
                return self._info()
            if self._starting:
                raise RuntimeError("arm_servo start is already in progress")
            if arg_dry is not None:
                self._dry_run = arg_dry
            if arg_speed is not None:
                self._arm_speed = arg_speed
            self._refresh_descriptor(verified=not self._dry_run)
            if not self._dry_run:
                self._check_conflict()
                # fail before touching controllers if live limits/feedback are unusable
                limits, verified = _limits(self.device, require_live=True)
                if not verified:
                    raise RuntimeError("live /robot_description limits are required")
                self._validate_measured(self.device.arm_joint_positions(max_age_s=0.5), limits)
            # Reserve the start before releasing the lock for process spawning.
            # stop()/pause_for_explicit_command() invalidate this generation.
            self._starting = True
            self._start_generation += 1
            generation = self._start_generation

        inbox = closing = process = None
        try:
            self._ensure_urdf_publisher()
            inbox, closing, process = self._spawn_receiver(topic)
            with self._lock:
                if not self._starting or self._start_generation != generation:
                    raise RuntimeError("arm_servo start was cancelled")
                if not self._dry_run:
                    # Ownership can change while the receiver process starts.
                    self._check_conflict()
                self._inbox = inbox
                self._closing = closing
                self._process = process
                self._input_topic = topic
                # Ownership of the spawned receiver moved into the plugin;
                # local variables must not close it on the success path.
                inbox = closing = process = None
                try:
                    self._arm_session()
                except Exception:
                    self._cleanup_failed_session_locked()
                    self._discard_receiver_locked()
                    raise
                self._running = True
                self._paused = False
                self._error = ""
                self._loop_closing.clear()
                thread = threading.Thread(target=self._loop, daemon=True, name="panther_arm_servo")
                self._loop_thread = thread
                thread.start()
        finally:
            with self._lock:
                if self._start_generation == generation:
                    self._starting = False
            # Cancelled or failed before ownership transfer: release the
            # receiver that was spawned outside the lock.
            if process is not None or closing is not None or inbox is not None:
                self._close_receiver(process, closing, inbox)
        print(
            f"[arm_servo] streaming {topic} -> {FORWARD} (16-DoF, frame={FRAME}, dry_run={self._dry_run})",
            flush=True,
        )
        return self._info()

    def start_local(self, *, dry_run: bool | None = None) -> dict:
        """Start an in-process continuous joint stream for the grasp task.

        This path exists so the interactive grasp task uses the same controller
        ownership, measured-pose limiting, watchdog and 50 Hz publisher as the
        external ActuCore ``arm_servo`` topic rather than duplicating them.  It
        never opens a Domain-42 receiver.
        """
        with self._lock:
            if self._running or self._starting:
                raise RuntimeError("arm_servo is already running/starting; stop it before starting a grasp task")
            if dry_run is not None:
                if type(dry_run) is not bool:
                    raise ValueError("arm_servo.dry_run must be boolean")
                self._dry_run = dry_run
            self._refresh_descriptor(verified=not self._dry_run)
            if not self._dry_run:
                # start_local is called by the active grasp task itself; every
                # other owner (arm_control/teleop) is still rejected.
                self._check_conflict(allow_grasp_task=True)
                limits, verified = _limits(self.device, require_live=True)
                if not verified:
                    raise RuntimeError("live /robot_description limits are required")
                self._validate_measured(self.device.arm_joint_positions(max_age_s=0.5), limits)
            try:
                self._arm_session()
            except Exception:
                self._cleanup_failed_session_locked()
                raise
            self._running = True
            self._paused = False
            self._local_mode = True
            self._input_topic = ""
            self._pending = None
            self._error = ""
            self._loop_closing.clear()
            thread = threading.Thread(target=self._loop, daemon=True, name="panther_arm_servo_local")
            self._loop_thread = thread
            thread.start()
        print(
            f"[arm_servo] local grasp stream -> {FORWARD} (16-DoF, frame={FRAME}, dry_run={self._dry_run})",
            flush=True,
        )
        return self._info()

    def submit_local(self, values, *, ttl_ms: float = 150.0) -> dict:
        """Submit one in-process 16-joint target to the active local stream."""
        if len(values) != DOF:
            raise ValueError("local arm_servo target requires 16 joint values")
        ttl = finite_number(ttl_ms, "ttl_ms")
        if not 0.0 < ttl <= MAX_TTL_MS:
            raise ValueError(f"ttl_ms must be in (0, {MAX_TTL_MS}]")
        now = time.monotonic()
        wall = time.time()
        with self._lock:
            if not self._running or not self._local_mode:
                raise RuntimeError("local arm_servo stream is not running")
            if self._paused:
                raise RuntimeError("local arm_servo stream is paused: " + (self._error or "user stop"))
            measured = self.device.arm_joint_positions(max_age_s=MAX_OBS_AGE_MS / 1000.0)
            if measured is None:
                raise RuntimeError("fresh /joint_states for all 16 arm joints is required")
            self._local_seq += 1
            message = {
                "schema": "motus.control/1",
                "mode": "joint_position",
                "dof": DOF,
                "source": "panther_grasp_local",
                "priority": 10,
                "seq": self._local_seq,
                "values": [float(value) for value in values],
                "stamp_ms": int(math.ceil(wall * 1000.0)),
                "obs_stamp_ms": int(math.ceil(wall * 1000.0)),
                "ttl_ms": ttl,
            }
            return self._accept(message, now)

    def stop_local(self) -> dict:
        """Stop a local grasp stream and restore the controllers it changed."""
        with self._lock:
            if not self._local_mode:
                return self._info()
            # Keep the lock held across check and stop (RLock) so a concurrent
            # remote start cannot slip in between and be stopped by mistake.
            return self._stop_stream()

    def _spawn_receiver(self, topic: str):
        ctx = mp.get_context("spawn")
        inbox = ctx.Queue(maxsize=1)
        closing = ctx.Event()
        ready = ctx.Event()
        profile = "/opt/phanthy-motus/dds-local.xml"
        domain = int(os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", "42"))
        process = ctx.Process(
            target=_receive,
            args=(topic, domain, profile, inbox, ready, closing),
            daemon=True,
            name="panther_arm_servo_input",
        )
        try:
            process.start()
        except Exception as exc:
            raise RuntimeError(f"failed to start input receiver: {exc}") from exc
        if not ready.wait(8.0) or not process.is_alive():
            self._close_receiver(process, closing, inbox)
            raise RuntimeError("control input receiver did not start")
        return inbox, closing, process

    @staticmethod
    def _close_receiver(process, closing, inbox):
        if closing is not None:
            try:
                closing.set()
            except Exception:
                pass
        if process is not None:
            try:
                process.join(timeout=2)
                if process.is_alive():
                    process.terminate()
                    process.join(timeout=2)
            except Exception:
                pass
        if inbox is not None:
            try:
                inbox.close()
            except Exception:
                pass

    def _discard_receiver_locked(self):
        process, closing, inbox = self._process, self._closing, self._inbox
        self._process = self._closing = self._inbox = None
        self._close_receiver(process, closing, inbox)

    @staticmethod
    def _validate_measured(measured, limits) -> list[float]:
        if measured is None or len(measured) != DOF:
            raise RuntimeError("fresh /joint_states for all 16 arm joints is required")
        out = []
        for name, value in zip(ALL_JOINTS, measured):
            lo, hi = limits[name]
            if not isinstance(value, (int, float)) or not math.isfinite(float(value)):
                raise ValueError(f"measured {name} is not finite")
            if not lo - START_LIMIT_TOL_RAD <= float(value) <= hi + START_LIMIT_TOL_RAD:
                raise ValueError(f"measured {name}={value:.4f} is outside URDF limits [{lo:.4f}, {hi:.4f}]")
            out.append(_clamp(float(value), lo, hi))
        return out

    def _prepare_hardware(self, limits) -> list[float]:
        dev = self.device
        dev._ensure_motion_ready()
        states = dev.controller_states(max_cache_age_s=0.0)
        self._validate_measured(dev.arm_joint_positions(max_age_s=0.5), limits)
        forward_active = states.get(FORWARD) == "active"
        active_jtc = [name for name in JTC if states.get(name) == "active"]
        restore = () if forward_active else tuple(active_jtc)
        try:
            if not forward_active:
                dev._switch_controllers_exact([FORWARD], active_jtc)
                states = dev.controller_states(max_cache_age_s=0.0)
            dev._require_states(
                states,
                {
                    FORWARD: "active",
                    **{name: "inactive" for name in JTC},
                },
            )
        except Exception:
            if restore:
                try:
                    dev._switch_controllers_exact(list(restore), [FORWARD])
                except Exception:
                    pass
            raise
        self._restore = restore
        self._controllers_owned = True
        return self._validate_measured(dev.arm_joint_positions(max_age_s=0.5), limits)

    def _restore_controllers(self):
        restore = tuple(self._restore)
        if not restore:
            return
        dev = self.device
        states = dev.controller_states(max_cache_age_s=0.0)
        enable = [name for name in restore if states.get(name) != "active"]
        disable = [FORWARD] if states.get(FORWARD) == "active" else []
        if enable or disable:
            dev._switch_controllers_exact(enable, disable)
            states = dev.controller_states(max_cache_age_s=0.0)
        dev._require_states(states, {FORWARD: "inactive", **{name: "active" for name in restore}})
        self._restore = ()

    def _arm_session(self):
        """(Re)initialize sink, limiter and feedback baseline for a start/resume."""
        limits, verified = _limits(self.device, require_live=True) if not self._dry_run else _limits(self.device)
        if not self._dry_run and not verified:
            raise RuntimeError("live /robot_description limits are required for live arm_servo")
        self._descriptor_raw = build_descriptor(
            limits,
            expected_hz=self._expected_hz,
            arm_speed=self._arm_speed,
            urdf_topic=self._urdf_topic,
        )
        self._descriptor = parse_descriptor(self._descriptor_raw)
        measured = self.device.arm_joint_positions(max_age_s=0.5) if hasattr(self.device, "arm_joint_positions") else None
        if measured is not None:
            measured = self._validate_measured(measured, limits)
        if self._dry_run:
            if measured is None:
                measured = [0.0] * DOF
        else:
            measured = self._prepare_hardware(limits)
        self._limiter = Limiter(measured, self._descriptor, self._arm_speed, self._accel)
        self._held_pose = list(measured)
        self._sink = ControlSink(
            self._descriptor,
            self._apply,
            on_watchdog=lambda: self._hold("watchdog hold"),
            on_abort=lambda: self._hold("watchdog stand-down"),
            clock=lambda: time.monotonic() * 1000.0,
            wall_clock=lambda: time.time() * 1000.0,
            max_ttl_ms=MAX_TTL_MS,
            future_tolerance_ms=FUTURE_TOLERANCE_MS,
            require_observation=True,
            min_stamp_ms=time.time() * 1000.0,
            require_live_lease=True,
            burst_velocity_window=True,
        )
        self._sink.rebase(tuple(measured))
        self._target = None
        self._holding = False
        self._pending = None
        self._lease_until = 0.0
        self._session_started = time.monotonic()
        self._last_step = self._session_started
        self._needs_rebase = False
        self._last_values = None
        self._last_outcome = None
        self._rejects.clear()
        self._local_seq = 0

    def _cleanup_failed_session_locked(self):
        """Restore controllers if session setup switched them before failing."""
        if not self._dry_run and self._controllers_owned:
            try:
                self._restore_controllers()
            except Exception as exc:
                self._error = (
                    f"{self._error}; controller restore failed: {exc}"
                    if self._error
                    else f"controller restore failed: {exc}"
                )
            self._controllers_owned = False

    def _resume(self) -> dict:
        with self._lock:
            if self._starting:
                raise RuntimeError("arm_servo start is still in progress")
            if not self._running or self._sink is None:
                raise RuntimeError("arm_servo is not running; start it first")
            if not self._paused:
                return self._info()
            if self._process is None or not self._process.is_alive():
                raise RuntimeError("control input receiver is not alive; stop and start again")
            if not self._dry_run:
                self._check_conflict()
            self._drain_inbox_locked()
            try:
                self._arm_session()
            except Exception as exc:
                self._cleanup_failed_session_locked()
                self._error = str(exc)
                raise
            self._paused = False
            self._error = ""
        return self._info()

    def _pause(self) -> dict:
        with self._lock:
            if not self._running:
                return self._info()
            if self._paused:
                return self._info()
            self._paused = True
            self._hold("paused")
            self._drain_inbox_locked()
            if not self._dry_run and self._controllers_owned:
                try:
                    self._restore_controllers()
                except Exception as exc:
                    self._error = f"controller restore failed: {exc}"
                    raise
                self._controllers_owned = False
            return self._info()

    def pause_for_explicit_command(self, sides=None):
        """Called under ``device._arm_lock`` before arm_control/teleop takes the arms."""
        del sides
        with self._lock:
            if self._starting:
                # Cancel a start that is still spawning its receiver; the
                # pending start will discard that receiver when it wakes up.
                self._starting = False
                self._start_generation += 1
            if not self._running or self._paused:
                return
            if self._dry_run:
                return
            self._pause()

    def _drain_inbox_locked(self):
        inbox = self._inbox
        if inbox is not None:
            while True:
                try:
                    inbox.get_nowait()
                except Exception:
                    break
        self._pending = None

    def _stop_stream(self) -> dict:
        error = None
        with self._lock:
            was_starting = self._starting
            if was_starting:
                self._starting = False
                self._start_generation += 1
            was_running = self._running
            topic = self._input_topic
            if was_running:
                self._paused = True
                self._hold("stopped")
                if not self._dry_run and self._controllers_owned:
                    try:
                        self._restore_controllers()
                    except Exception as exc:
                        error = f"controller restore failed: {exc}"
                        self._error = error
                    self._controllers_owned = False
            self._running = False
            self._paused = False
            self._local_mode = False
            self._loop_closing.set()
            thread = self._loop_thread
            self._loop_thread = None
            process, closing, inbox = self._process, self._closing, self._inbox
            self._process = self._closing = self._inbox = None
            self._input_topic = ""
            sink, self._sink = self._sink, None
            self._limiter = None
            self._target = None
            self._pending = None
            self._lease_until = 0.0
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2)
        self._close_receiver(process, closing, inbox)
        if sink is not None:
            sink.reset()
        if was_running:
            print(f"[arm_servo] stopped ({topic})", flush=True)
        if error:
            raise RuntimeError(error)
        return {"state": "idle"}

    def _info(self) -> dict:
        with self._lock:
            sink = self._sink
            state = "idle"
            if self._starting:
                state = "starting"
            elif self._running:
                if self._paused:
                    state = "paused"
                elif self._target is not None and time.monotonic() < self._lease_until:
                    state = "running"
                else:
                    state = "ready"
            return {
                "state": state,
                "local_mode": self._local_mode,
                "input": self._input_topic,
                "urdf_topic": self._urdf_topic,
                "urdf_published": self._urdf_published_now(),
                "dry_run": self._dry_run,
                "arm_speed": self._arm_speed,
                "max_accel_rad_s2": self._accel,
                "expected_hz": self._expected_hz,
                "control_interface": copy.deepcopy(self._descriptor_raw),
                "applied": self._applied,
                "dry_run_applied": self._dry_run_applied,
                "holds": self._holds,
                "error": self._error,
                "last_command": dict(self._last_command) if self._last_command else None,
                "last_outcome": dict(self._last_outcome) if self._last_outcome else None,
                "recent_rejects": list(self._rejects),
                "last_values": list(self._last_values) if self._last_values is not None else None,
                "awaiting_rebase": bool(self._needs_rebase),
                "held_pose": list(self._held_pose) if self._held_pose is not None else None,
                "sink": sink.stats() if sink is not None else None,
            }

    # ── streaming loop ───────────────────────────────────────────────────────

    def _accept(self, command, received):
        if received < self._session_started:
            self._last_command = {
                "verdict": Verdict.REJECTED.value,
                "reason": "input predates the current start/resume",
            }
            return {"verdict": Verdict.REJECTED.value, "reason": self._last_command["reason"]}
        deadline = received + WATCHDOG_MS / 1000.0
        if deadline <= time.monotonic():
            self._last_command = {"verdict": "rejected", "reason": "input expired in receiver queue"}
            return {"verdict": "rejected", "reason": self._last_command["reason"]}
        outcome = self._sink.submit(command)
        self._last_command = {"verdict": outcome.verdict.value, "reason": outcome.reason}
        if outcome.applied:
            expires_at = outcome.expires_at_ms
            self._lease_until = (
                min(deadline, expires_at / 1000.0) if expires_at is not None else deadline
            )
            self._holding = False
        else:
            self._rejects.append(f"{outcome.verdict.value}: {outcome.reason}")
            del self._rejects[:-10]
        return {
            "verdict": outcome.verdict.value,
            "reason": outcome.reason,
            "applied": bool(outcome.applied),
            "values": list(outcome.values) if outcome.values is not None else None,
            "warnings": list(outcome.warnings),
        }

    def _apply(self, values, _gripper=None):
        with self._lock:
            if self._paused or not self._running:
                return
            self._target = [float(v) for v in values]
            self._holding = False
            if self._dry_run:
                self._dry_run_applied += 1
            self._applied += 1

    def _hold(self, reason: str = "hold"):
        self._holds += 1
        self._holding = True
        self._target = None
        self._lease_until = 0.0
        if self._limiter is not None:
            self._limiter.hold()
            self._held_pose = list(self._limiter.q)
        self._needs_rebase = True
        self._last_outcome = {"verdict": "hold", "reason": reason, "at_ms": int(time.time() * 1000)}

    def _fail(self, message: str):
        """Pause streaming, hold, and restore controllers after a runtime fault."""
        self._error = message
        self._paused = True
        self._hold(message)
        if not self._dry_run and self._controllers_owned:
            try:
                self._restore_controllers()
            except Exception as exc:
                self._error += f"; controller restore failed: {exc}"
            self._controllers_owned = False

    def _step(self):
        with self._lock:
            if not self._running or self._paused:
                return
            now = time.monotonic()
            if self._process is not None and not self._process.is_alive():
                self._fail("control input receiver exited; stop and start again")
                return
            if self._inbox is not None:
                try:
                    self._pending = self._inbox.get_nowait()
                except queue.Empty:
                    pass
            if self._pending is not None:
                command, received = self._pending
                self._pending = None
                self._accept(command, received)
            outcome = self._sink.tick()
            if outcome is not None:
                self._last_outcome = {
                    "verdict": outcome.verdict.value,
                    "reason": outcome.reason,
                    "at_ms": int(time.time() * 1000),
                }
            if self._target is not None and now >= self._lease_until:
                self._hold("command expiry")
            limiter = self._limiter
            if limiter is None:
                return
            if self._target is not None:
                q = limiter.step(self._target, now - self._last_step)
            else:
                limiter.hold()
                q = limiter.q
            self._last_step = now
            if self._needs_rebase and self._sink is not None:
                self._sink.rebase(tuple(q))
                self._needs_rebase = False
            if not self._dry_run:
                if not self._controllers_owned:
                    return
                publisher = getattr(self.device, "_dual_arm_pub", None)
                if publisher is None or not publisher.get_subscription_count():
                    self._fail("no matched forward-position controller subscriber")
                    return
                self.device._publish_arm_positions(list(q))
                self._last_values = [float(v) for v in q]

    def _loop(self):
        delay = 1.0 / OUTPUT_HZ
        while not self._loop_closing.wait(delay):
            started = time.monotonic()
            try:
                self._step()
            except Exception as exc:
                with self._lock:
                    self._fail(f"{type(exc).__name__}: {exc}")
            delay = max(0.0, 1.0 / OUTPUT_HZ - (time.monotonic() - started))

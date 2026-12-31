"""ActuCore motus.control/1 20-DoF whole-body joint_position sink for Kuavo 5-W.

Single ControlSink ingests one 20-DoF upper/lower-body command per 50 Hz tick
under a single publish lock (preventing cross-card clock tearing and
interleaving), with change-gated steady-state channel publishing (hold/baseline
frames always flush all 3 channels immediately):
- indices ``0..3``   (``torso``): ``knee_joint``, ``leg_joint``,
  ``waist_pitch_joint``, ``waist_yaw_joint`` -> ROS 1 ``/lb_leg_traj`` (deg)
- indices ``4..17``  (``left_arm``, ``right_arm``): ``zarm_l1_joint..l7``,
  ``zarm_r1_joint..r7`` -> ROS 1 ``/kuavo_arm_traj`` (deg)
- indices ``18..19`` (``head``): ``zhead_1_joint``, ``zhead_2_joint``
  -> ROS 1 ``/robot_head_motion_data`` (deg)

Design guarantees:
- No flying wires: ``start()`` requires an explicit absolute ``input_topic``.
- Fail-closed limits & baseline: never publishes fabricated +/-pi limits when
  live ``sensors.joint_bounds('leg'/'arm')`` or URDF head limits are unverified,
  and refuses live ``start``/``resume`` until a fresh measured 20-DoF baseline
  exists so the first command cannot bypass slew/velocity clamping.
- Full driver motion gate & ownership protocol: checks
  ``bundle.state.require_motion_enabled()`` on ``start``/``resume``, acquires
  ``arms``/``lower_body``/``head`` leases via ``bundle.start_motion(...)``,
  re-checks ``bundle.state.require_motion((CARD_CONTROL_MODE,))`` and
  ``bundle.ros1.connection`` generation on every apply/tick, and pauses the
  bundle on publish/disconnect errors instead of letting the worker die silently.
- Thread-safe one-tick dispatch: a dedicated publish lock serializes the 3 ROS 1
  topic publishes between the 50 Hz worker and ``pause``/``stop``/``preempt``
  holds so no card thread can interleave across channels (if the ROS 1 bridge
  drops mid-tick, the worker fails closed, holds, and pauses the bundle).
- Pause semantics: ``_pause()``, ``_stop()``, and ``preempt()`` publish a final
  measured-pose hold frame and release leases; ``mark_paused()`` (called under
  ``tracker.lock`` by ``bundle.pause()``) only sets the paused flag and clears
  leases, relying on ``bundle.pause()``'s ``/enable_control=False``.
- Publishes verified runtime URDF on a latched ROS 2 topic via
  ``common.urdf_topic.LatchedUrdfPublisher`` so ActuCore ``spatial_action_sequence``
  needs no separate ``model`` card on the canvas.
"""

from __future__ import annotations

import json
import math
import threading
import time
import xml.etree.ElementTree as ET

from common.control import ControlSink
from common.urdf_topic import LatchedUrdfPublisher
from head_limits import (
    DEFAULT_MAX_WY as _HEAD_DEFAULT_MAX_WY,
    DEFAULT_MAX_WZ as _HEAD_DEFAULT_MAX_WZ,
    DEFAULT_PITCH_MAX_DEG as _HEAD_DEFAULT_PITCH_MAX_DEG,
    DEFAULT_PITCH_MIN_DEG as _HEAD_DEFAULT_PITCH_MIN_DEG,
    DEFAULT_YAW_MAX_DEG as _HEAD_DEFAULT_YAW_MAX_DEG,
    DEFAULT_YAW_MIN_DEG as _HEAD_DEFAULT_YAW_MIN_DEG,
    HARD_MAX_PITCH_DEG_S as _HEAD_HARD_MAX_PITCH_DEG_S,
    HARD_MAX_YAW_DEG_S as _HEAD_HARD_MAX_YAW_DEG_S,
    HARD_PITCH_MAX_DEG as _HEAD_HARD_PITCH_MAX_DEG,
    HARD_PITCH_MIN_DEG as _HEAD_HARD_PITCH_MIN_DEG,
)

TORSO_JOINT_NAMES = (
    "knee_joint",
    "leg_joint",
    "waist_pitch_joint",
    "waist_yaw_joint",
)
ARM_JOINT_NAMES = tuple(
    f"zarm_{side}{i}_joint" for side in ("l", "r") for i in range(1, 8)
)
# Wire convention: zhead_1_joint is yaw (left-positive), zhead_2_joint is pitch
# (down-positive, matching /sensors_data_raw q[19] and /robot_head_motion_data.joint_data[1]).
HEAD_JOINT_NAMES = ("zhead_1_joint", "zhead_2_joint")
WHOLE_BODY_JOINT_NAMES = TORSO_JOINT_NAMES + ARM_JOINT_NAMES + HEAD_JOINT_NAMES
TORSO_DOF = len(TORSO_JOINT_NAMES)  # 4
ARM_DOF = len(ARM_JOINT_NAMES)      # 14
HEAD_DOF = len(HEAD_JOINT_NAMES)    # 2
DOF = len(WHOLE_BODY_JOINT_NAMES)   # 20

# Kuavo 5-W v63 head command limits imported from head_servo.py (single source of truth):
# - Yaw: +/-28 deg soft limit (head_servo.DEFAULT_YAW_*, 2 deg braking margin inside +/-30 deg
#   mechanical stop).
# - Pitch: +/-22 deg soft limit (head_servo.DEFAULT_PITCH_*, 3 deg braking margin inside +/-25 deg
#   HeadPlugin firmware limit). Commands are strictly capped at HEAD_BOUNDS_RAD (+/-22 deg);
#   only rest-pose admission (_check_baseline_in_bounds) allows up to HEAD_BASELINE_BOUNDS_RAD
#   (+/-25 deg, matching head_servo.HARD_PITCH_*) so a previously sagged rest pitch (+24.8 deg on
#   #026) is still admitted and steered inward instead of locking out start().
HEAD_BOUNDS_RAD = (
    (math.radians(_HEAD_DEFAULT_YAW_MIN_DEG), math.radians(_HEAD_DEFAULT_YAW_MAX_DEG)),
    (math.radians(_HEAD_DEFAULT_PITCH_MIN_DEG), math.radians(_HEAD_DEFAULT_PITCH_MAX_DEG)),
)
HEAD_BASELINE_BOUNDS_RAD = (
    HEAD_BOUNDS_RAD[0],
    (math.radians(_HEAD_HARD_PITCH_MIN_DEG), math.radians(_HEAD_HARD_PITCH_MAX_DEG)),
)
DEFAULT_HEAD_YAW_MAX_SPEED_RAD_S = _HEAD_DEFAULT_MAX_WZ    # 0.45 rad/s (head_servo.DEFAULT_MAX_WZ)
DEFAULT_HEAD_PITCH_MAX_SPEED_RAD_S = _HEAD_DEFAULT_MAX_WY  # 0.35 rad/s (head_servo.DEFAULT_MAX_WY)
DEFAULT_HEAD_MAX_SPEED_RAD_S = DEFAULT_HEAD_YAW_MAX_SPEED_RAD_S

CARD_CONTROL_MODE = 3
DEFAULT_EXPECTED_HZ = 50.0
MAX_HZ = 100.0
# Timing basis (measured on Kuavo 5-W #026 over local rosbridge + DDS):
# - /sensors_data_raw publishes at >=100 Hz; end-to-end sensor -> ActuCore -> DDS
#   -> driver observation age is <60 ms on #026. WATCHDOG_MS = 200 (10 ticks at
#   50 Hz) matches rm75_6f_v / g1 / tianyi2.0; MAX_OBS_AGE_MS = 300 matches
#   those drivers as well.
WATCHDOG_MS = 200
MAX_OBS_AGE_MS = 300
MAX_COMMAND_TTL_MS = 300
MAX_MSG_BYTES = 16384

# Speed caps (estimated conservative defaults well below Kuavo 5-W runtime URDF motor
# velocity limits: torso joints 25.33 rad/s, arm joints 13.0-17.5 rad/s, head joints 2.198 rad/s;
# head yaw/pitch 0.45/0.35 rad/s match head_servo.DEFAULT_MAX_WZ/DEFAULT_MAX_WY).
# Kuavo 5-W #026 measured free-space tracking lag at 80% of these defaults:
#   torso @ 0.28 rad/s (0.8 * 0.35): 0.0747 rad; arm @ 0.80 rad/s (0.8 * 1.0): 0.1160 rad.
# Hard ceilings prevent config typos from commanding unsafe per-tick step jumps into
# mechanical stops; head ceilings import head_servo.HARD_MAX_YAW/PITCH_DEG_S (50/40 deg/s).
DEFAULT_TORSO_MAX_SPEED_RAD_S = 0.35
DEFAULT_ARM_MAX_SPEED_RAD_S = 1.0
HARD_MAX_TORSO_SPEED_RAD_S = 1.0
HARD_MAX_ARM_SPEED_RAD_S = 1.5
HARD_MAX_HEAD_YAW_SPEED_RAD_S = math.radians(_HEAD_HARD_MAX_YAW_DEG_S)
HARD_MAX_HEAD_PITCH_SPEED_RAD_S = math.radians(_HEAD_HARD_MAX_PITCH_DEG_S)
BOUNDS_CACHE_TTL_S = 0.5

_GROUPS = (
    {"name": "torso", "offset": 0, "count": 4, "unit": "rad", "resource": "lower_body", "cost_tier": 1},
    {"name": "left_arm", "offset": 4, "count": 7, "unit": "rad", "resource": "arm_l", "cost_tier": 0},
    {"name": "right_arm", "offset": 11, "count": 7, "unit": "rad", "resource": "arm_r", "cost_tier": 0},
    {"name": "head", "offset": 18, "count": 2, "unit": "rad", "resource": "head", "cost_tier": 0},
)
# Driver ActionTracker channels owned by this card (base stays independent).
_TRACKER_CHANNELS = ("arms", "lower_body", "head")
_PRIMARY_CHANNEL = "arms"

_DRY_RUN_LOWER = tuple([-math.pi] * DOF)
_DRY_RUN_UPPER = tuple([math.pi] * DOF)


def _positive(value, name: str, ceiling: float | None = None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a positive finite number")
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"{name} must be > 0")
    if ceiling is not None and val > ceiling:
        raise ValueError(f"{name} must be <= {ceiling:g}")
    return val


def _safe_err(exc: Exception) -> str:
    return str(exc).encode("unicode_escape").decode("ascii")[:400]


def _log(msg: str) -> None:
    safe = str(msg).encode("unicode_escape").decode("ascii")[:400]
    print(f"[whole_body_servo] {safe}", flush=True)


def _qos_best_effort():
    try:
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        return QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )
    except Exception:
        return 1


def _parse_urdf_head_bounds(
    urdf_xml: str,
    target_bounds: tuple[tuple[float, float], ...] = HEAD_BOUNDS_RAD,
) -> list[tuple[float, float]] | None:
    """Intersect target_bounds with runtime URDF <limit> for zhead_1/2."""
    if not urdf_xml or not urdf_xml.strip():
        return None
    try:
        root = ET.fromstring(urdf_xml)
    except Exception:
        return None
    out: list[tuple[float, float]] = []
    for name, (soft_lo, soft_hi) in zip(HEAD_JOINT_NAMES, target_bounds):
        joint = root.find(f"joint[@name='{name}']")
        if joint is None:
            return None
        lim = joint.find("limit")
        if lim is None:
            return None
        try:
            u_lo = float(lim.get("lower"))
            u_hi = float(lim.get("upper"))
        except (TypeError, ValueError):
            return None
        lo = max(soft_lo, u_lo)
        hi = min(soft_hi, u_hi)
        if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
            return None
        out.append((lo, hi))
    return out


def _pull_head_pitch_inward(q: list[float]) -> list[float]:
    """Clamp ONLY head pitch to soft command bounds (+/-22 deg) for ControlSink rebase."""
    out = list(q)
    pitch_idx = TORSO_DOF + ARM_DOF + 1
    if pitch_idx < len(out):
        p_lo, p_hi = HEAD_BOUNDS_RAD[1]
        if out[pitch_idx] < p_lo or out[pitch_idx] > p_hi:
            out[pitch_idx] = max(p_lo, min(p_hi, out[pitch_idx]))
    return out


def _clamp_head_pitch_mechanical(q: list[float]) -> list[float]:
    """Clamp ONLY head pitch to mechanical/firmware stop (+/-25 deg) for published hold frames."""
    out = list(q)
    pitch_idx = TORSO_DOF + ARM_DOF + 1
    if pitch_idx < len(out):
        h_lo, h_hi = HEAD_BASELINE_BOUNDS_RAD[1]
        if out[pitch_idx] < h_lo or out[pitch_idx] > h_hi:
            out[pitch_idx] = max(h_lo, min(h_hi, out[pitch_idx]))
    return out


def _check_baseline_in_bounds(
    q0: list[float],
    desc: dict,
    *,
    head_baseline_bounds: list[tuple[float, float]] | None = None,
) -> str | None:
    """Fail closed if the measured rest pose is outside verified bounds.

    Command limits for head pitch stay at head_servo.DEFAULT_PITCH_* (+/-22 deg), while
    rest-pose admission widens ONLY zhead_2_joint to the intersection of the runtime URDF
    limit and HEAD_BASELINE_BOUNDS_RAD (+/-25 deg) so a sagged rest pose (+24.8 deg on #026)
    can still start and steer inward without ever exceeding the URDF mechanical stop.
    """
    limits = desc.get("limits") or {}
    lower = limits.get("lower") or ()
    upper = limits.get("upper") or ()
    names = desc.get("joint_names") or WHOLE_BODY_JOINT_NAMES
    pitch_lo, pitch_hi = (
        head_baseline_bounds[1]
        if head_baseline_bounds and len(head_baseline_bounds) >= 2
        else HEAD_BASELINE_BOUNDS_RAD[1]
    )
    for i, val in enumerate(q0):
        if i < len(lower) and i < len(upper):
            lo, hi = lower[i], upper[i]
            if names[i] == "zhead_2_joint":
                lo = min(lo, pitch_lo)
                hi = max(hi, pitch_hi)
            if val < lo or val > hi:
                return (
                    f"measured baseline for {names[i]} ({val:.4f} rad) "
                    f"outside verified bounds [{lo:.4f}, {hi:.4f}] (fail-closed)"
                )
    return None


def build_descriptor(
    leg_bounds=None,
    arm_bounds=None,
    head_bounds=None,
    *,
    expected_hz: float = DEFAULT_EXPECTED_HZ,
    torso_max_speed_rad_s: float = DEFAULT_TORSO_MAX_SPEED_RAD_S,
    arm_max_speed_rad_s: float = DEFAULT_ARM_MAX_SPEED_RAD_S,
    head_max_speed_rad_s: float = DEFAULT_HEAD_YAW_MAX_SPEED_RAD_S,
    urdf_topic: str = "",
    dry_run: bool = False,
) -> dict:
    """Build a motus.control/1 descriptor for Kuavo 5-W 20-DoF whole-body servo."""
    hz = _positive(expected_hz, "expected_hz", MAX_HZ)
    torso_spd = _positive(torso_max_speed_rad_s, "torso_max_speed_rad_s", HARD_MAX_TORSO_SPEED_RAD_S)
    arm_spd = _positive(arm_max_speed_rad_s, "arm_max_speed_rad_s", HARD_MAX_ARM_SPEED_RAD_S)
    head_yaw_spd = _positive(head_max_speed_rad_s, "head_max_speed_rad_s", HARD_MAX_HEAD_YAW_SPEED_RAD_S)
    head_spds = [
        head_yaw_spd,
        min(head_yaw_spd, DEFAULT_HEAD_PITCH_MAX_SPEED_RAD_S, HARD_MAX_HEAD_PITCH_SPEED_RAD_S),
    ]

    if (
        leg_bounds
        and len(leg_bounds) == TORSO_DOF
        and arm_bounds
        and len(arm_bounds) == ARM_DOF
        and head_bounds
        and len(head_bounds) == HEAD_DOF
    ):
        combined = list(leg_bounds) + list(arm_bounds) + list(head_bounds)
        lower = [float(lo) for lo, _ in combined]
        upper = [float(hi) for _, hi in combined]
    elif dry_run:
        lower = list(_DRY_RUN_LOWER)
        upper = list(_DRY_RUN_UPPER)
    else:
        raise ValueError(
            "verified leg_bounds (4), arm_bounds (14), and head_bounds (2) are required for live descriptor"
        )

    period = 1.0 / hz
    torso_step = torso_spd * period
    arm_step = arm_spd * period
    max_delta = [torso_step] * TORSO_DOF + [arm_step] * ARM_DOF + [s * period for s in head_spds]
    # Declared max_velocity matches the real configured speed cap enforced by step clamping at expected_hz.
    max_vel = [torso_spd] * TORSO_DOF + [arm_spd] * ARM_DOF + list(head_spds)
    descriptor = {
        "control_interface": "motus.control/1",
        "mode": "joint_position",
        "dof": DOF,
        "joint_names": list(WHOLE_BODY_JOINT_NAMES),
        "units": {"angle": "rad", "time": "s"},
        "base_axes": {"forward": "+x", "left": "+y", "up": "+z"},
        # Kuavo 5-W URDF base_link origin lies on the ground-contact plane (wheel hubs at
        # z = +0.13035 m with wheel radius 0.13035 m -> wheel bottom at z = 0.0 m; corroborated on
        # Kuavo 5-W #026 where standing torso link measures z = 0.9730 m above floor).
        # support_radius_m is intentionally omitted unless derived from runtime footprint
        # so downstream CoM guard stays explicitly off rather than asserting a guessed radius.
        "floor_z_m": 0.0,
        # Measured directly on Kuavo 5-W #026 runtime URDF (v63, resource/kuavo5w_model.urdf):
        # these 12 adjacent 2-hop/3-hop structural housing link pairs have invariant <20 mm
        # mechanical housing overlap/spacing across the full joint range (knee/waist pivots,
        # shoulder gimbal sockets, elbow/forearm/wrist housings).
        "disabled_collision_pairs": [
            ["base_link", "leg_link"],
            ["leg_link", "waist_yaw_link"],
            ["zarm_l1_link", "zarm_l3_link"],
            ["zarm_l2_link", "zarm_l4_link"],
            ["zarm_l4_link", "zarm_l6_link"],
            ["zarm_l4_link", "zarm_l7_link"],
            ["zarm_l5_link", "zarm_l7_link"],
            ["zarm_r1_link", "zarm_r3_link"],
            ["zarm_r2_link", "zarm_r4_link"],
            ["zarm_r4_link", "zarm_r6_link"],
            ["zarm_r4_link", "zarm_r7_link"],
            ["zarm_r5_link", "zarm_r7_link"],
        ],
        "limits": {
            "lower": lower,
            "upper": upper,
            "max_velocity": max_vel,
            "max_delta_per_step": max_delta,
        },
        "groups": [dict(g) for g in _GROUPS],
        "rate": {
            "expected_hz": hz,
            "max_hz": MAX_HZ,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
            "max_command_ttl_ms": MAX_COMMAND_TTL_MS,
        },
        "force_torque": None,
    }
    if urdf_topic:
        descriptor["urdf_topic"] = str(urdf_topic)
    if dry_run:
        descriptor["dry_run"] = True
    return descriptor


class _TransientLeaseError(RuntimeError):
    """Recoverable pre-lease condition (channels busy / temporary sensor gap): drop frame without pausing."""


class WholeBodyServo:
    """Single-ControlSink 20-DoF whole-body servo for Kuavo 5-W."""

    PREFIX = "whole_body_servo"

    def __init__(self, bundle, node, config: dict | None = None):
        cfg = dict(config or {})
        self.bundle = bundle
        self.node = node
        self._lock = threading.Lock()
        self._pub_lock = threading.Lock()
        self._start_lock = threading.Lock()
        self._expected_hz = _positive(
            cfg.get("expected_hz", DEFAULT_EXPECTED_HZ),
            "expected_hz",
            MAX_HZ,
        )
        self._torso_max_speed = _positive(
            cfg.get("torso_max_speed_rad_s", DEFAULT_TORSO_MAX_SPEED_RAD_S),
            "torso_max_speed_rad_s",
            HARD_MAX_TORSO_SPEED_RAD_S,
        )
        self._arm_max_speed = _positive(
            cfg.get("arm_max_speed_rad_s", DEFAULT_ARM_MAX_SPEED_RAD_S),
            "arm_max_speed_rad_s",
            HARD_MAX_ARM_SPEED_RAD_S,
        )
        self._head_max_speed = _positive(
            cfg.get("head_max_speed_rad_s", DEFAULT_HEAD_MAX_SPEED_RAD_S),
            "head_max_speed_rad_s",
            HARD_MAX_HEAD_YAW_SPEED_RAD_S,
        )
        self._dry_run = bool(cfg.get("dry_run", False))

        ns = (getattr(bundle, "namespace", "") or "kuavo5w").strip("/")
        self._urdf_topic = str(cfg.get("urdf_topic") or f"/{ns}/whole_body_servo/urdf")
        self._urdf_pub = LatchedUrdfPublisher(
            self._urdf_topic,
            urdf_getter=self._read_runtime_urdf,
        )

        self._running = False
        self._paused = False
        self._input_topic = ""
        self._sub = None
        self._sub_generation = 0
        self._stop_gen = 0
        self._sink: ControlSink | None = None
        self._worker: threading.Thread | None = None
        self._stop_ev = threading.Event()
        self._pending_cmd: dict | None = None
        self._last_outcome: dict | None = None
        self._last_tick_verdict: str | None = None
        self._applied_count = 0
        self._hold_count = 0
        self._tick_session: int | None = None
        self._error: str | None = None
        self._session = 0
        self._epoch = getattr(bundle, "_stop_epoch", 0)
        self._leases: dict[str, str] = {}
        self._generation: int | None = None
        self._last_pub_deg: tuple[int, list[float], list[float], list[float]] | None = None
        self._bounds_cache: tuple[float, list | None, list | None, list | None] = (0.0, None, None, None)
        self._head_baseline_bounds: list[tuple[float, float]] | None = None

    def _read_runtime_urdf(self) -> str:
        sensors = getattr(self.bundle, "sensors", None)
        if sensors is None:
            return ""
        getter = getattr(sensors, "runtime_urdf", None)
        if callable(getter):
            try:
                return str(getter() or "")
            except Exception:
                return ""
        return ""

    def _get_verified_bounds(self, *, refresh: bool = False) -> tuple[list | None, list | None, list | None]:
        now = time.monotonic()
        if not refresh:
            cached_at, leg_b, arm_b, head_b = self._bounds_cache
            if leg_b and arm_b and head_b and (now - cached_at) < BOUNDS_CACHE_TTL_S:
                return leg_b, arm_b, head_b
        sensors = getattr(self.bundle, "sensors", None)
        if sensors is None or not hasattr(sensors, "joint_bounds"):
            return None, None, None
        try:
            lb = sensors.joint_bounds("leg")
            ab = sensors.joint_bounds("arm")
            urdf_xml = self._read_runtime_urdf()
            hb = _parse_urdf_head_bounds(urdf_xml)
            hb_base = _parse_urdf_head_bounds(urdf_xml, HEAD_BASELINE_BOUNDS_RAD)
            if lb and len(lb) == TORSO_DOF and ab and len(ab) == ARM_DOF and hb and len(hb) == HEAD_DOF:
                self._bounds_cache = (now, list(lb), list(ab), list(hb))
                self._head_baseline_bounds = list(hb_base) if hb_base and len(hb_base) == HEAD_DOF else None
                return list(lb), list(ab), list(hb)
        except Exception:
            pass
        return None, None, None

    def _measured_q20(self) -> list[float] | None:
        sensors = getattr(self.bundle, "sensors", None)
        if sensors is None:
            return None
        jp = getattr(sensors, "joint_positions", None)
        if callable(jp):
            try:
                res = jp()
                if not res or len(res) < 2 or res[1] is None or len(res[0]) < DOF:
                    return None
                measured_at = float(res[1])
                if not math.isfinite(measured_at) or (time.monotonic() - measured_at) > (MAX_OBS_AGE_MS / 1000.0):
                    return None
                vals = [float(v) for v in res[0][:DOF]]
                if all(math.isfinite(v) for v in vals):
                    return vals
            except Exception:
                return None
        return None

    def _tracker_busy_channels(self) -> list[str]:
        tracker = getattr(self.bundle, "tracker", None)
        if tracker is None:
            return []
        lock = getattr(tracker, "lock", None)
        if lock is not None:
            with lock:
                active = dict(getattr(tracker, "_active", None) or {})
        else:
            active = dict(getattr(tracker, "_active", None) or {})
        return [ch for ch in _TRACKER_CHANNELS if ch in active]

    def _finish_lease_map(self, leases: dict[str, str], reason: str) -> None:
        if not leases:
            return
        tracker = getattr(self.bundle, "tracker", None)
        if tracker is None or not hasattr(tracker, "finish"):
            return
        for ch, aid in leases.items():
            try:
                tracker.finish(ch, aid, self.PREFIX, reason, {"state": reason})
            except Exception:
                pass

    def _release_leases(self, reason: str = "paused", *, expected_session: int | None = None) -> None:
        with self._lock:
            if expected_session is not None and self._session != expected_session:
                return
            leases = dict(self._leases)
            self._leases.clear()
            self._generation = None
        self._finish_lease_map(leases, reason)

    def _acquire_leases(self, *, expected_session: int | None = None) -> None:
        """Acquire arms/lower_body/head ownership via bundle.start_motion.

        Publishes one fresh unclamped measured-pose hold frame inside start_motion() (matching
        head_servo's zero_head handoff) and rebases ControlSink to that live pose, so ControlSink's
        own submit() freshness check decides whether the queued command is still valid afterward.
        """

        # Run pre-flight checks BEFORE entering bundle.start_motion() so transient card-level
        # conditions (busy channels, stale baseline, superseded stop) never raise inside
        # device.py's preparation-path try/except (which calls bundle.pause() on any exception).
        with self._lock:
            if (
                self._paused
                or not self._running
                or self._epoch != getattr(self.bundle, "_stop_epoch", 0)
                or (expected_session is not None and self._session != expected_session)
            ):
                raise InterruptedError("whole_body_servo superseded by stop")
        busy = self._tracker_busy_channels()
        if busy:
            raise _TransientLeaseError(f"channels busy: {', '.join(busy)}; stop current action first")
        if self._measured_q20() is None:
            raise _TransientLeaseError("measured 20-DoF joint baseline unavailable")

        published_initial = False
        skip_reason = ""

        def _publish_initial():
            nonlocal published_initial, skip_reason
            # Never raise through bundle.start_motion() — device.py wraps any publish()
            # exception as _UncertainMotionSend (permanent lockout). If preempted or sensor
            # feedback went stale during preparation, skip cleanly and handle after return.
            try:
                with self._lock:
                    if (
                        self._paused
                        or not self._running
                        or self._epoch != getattr(self.bundle, "_stop_epoch", 0)
                        or (expected_session is not None and self._session != expected_session)
                    ):
                        skip_reason = "superseded"
                        return
                    sink = self._sink
                # Read live measured pose after start_motion() (which may block across ROS 1
                # enable/mode/chassis transitions for several seconds) and publish a stationary
                # measured-pose hold frame before ControlSink admits any queued command.
                q_now = self._measured_q20()
                if q_now is None:
                    skip_reason = "baseline_unavailable"
                    return
                # Cancel residual /cmd_head_vel integration before absolute /robot_head_motion_data.
                # Safe here because the secondary 'head' lease is already held (acquired below before
                # start_motion(_PRIMARY_CHANNEL) invokes _publish_initial).
                zero_head = getattr(self.bundle, "zero_head", None)
                if callable(zero_head):
                    zero_head()
                # If head pitch sagged slightly past the +/-22 deg soft command bound (up to +/-25 deg
                # admitted by _check_baseline_in_bounds), pull ONLY head pitch inward to the soft bound
                # before ControlSink rebase so inward commands are never deadlocked by step clamping.
                q_init = _pull_head_pitch_inward(q_now)
                self._publish_atomic(q_init, expected_session=expected_session, count_as_applied=False)
                if sink is not None:
                    sink.rebase(q_init)
                published_initial = True
            except InterruptedError:
                skip_reason = "superseded"
                return

        # Acquire secondary channels (lower_body, head) with a no-op publish BEFORE acquiring
        # primary 'arms' with _publish_initial, so all three channels are owned before the first
        # 20-DoF frame is published across /lb_leg_traj, /kuavo_arm_traj, /robot_head_motion_data.
        secondary_leases: dict[str, str] = {}

        try:
            for ch in _TRACKER_CHANNELS:
                if ch == _PRIMARY_CHANNEL:
                    continue
                sec_lease = self.bundle.start_motion(
                    ch,
                    self.PREFIX,
                    (CARD_CONTROL_MODE,),
                    lambda: None,
                    None,
                    request_epoch=self._epoch,
                    notify=False,
                )
                secondary_leases[ch] = sec_lease[0]
            lease = self.bundle.start_motion(
                _PRIMARY_CHANNEL,
                self.PREFIX,
                (CARD_CONTROL_MODE,),
                _publish_initial,
                None,
                request_epoch=self._epoch,
                notify=False,
            )
        except Exception as exc:
            # Mirror device.py _UncertainMotionSend handling: start_motion() leaves the
            # primary tracker entry active with (exc.channel, exc.action_id) when publish()
            # fails mid-send. Pause the bundle BEFORE finishing leases so tracker.current()
            # recognizes this card, release all leases, and NEVER downgrade to transient drop.
            exc_channel = getattr(exc, "channel", None)
            exc_aid = getattr(exc, "action_id", None)
            if exc_channel is not None and exc_aid is not None:
                if hasattr(self.bundle, "pause"):
                    try:
                        self.bundle.pause(
                            str(exc),
                            status="error",
                            expected=(exc_channel, exc_aid),
                        )
                        exc._bundle_paused = True  # type: ignore[attr-defined]
                    except Exception:
                        pass
                self._finish_lease_map(secondary_leases, "error")
                self._finish_lease_map({exc_channel: exc_aid}, "error")
                raise
            self._finish_lease_map(secondary_leases, "cancelled")
            foreign_busy = bool(self._tracker_busy_channels())
            if not published_initial and isinstance(exc, RuntimeError):
                ros1 = getattr(self.bundle, "ros1", None)
                msg_low = str(exc).lower()
                if (
                    foreign_busy
                    or (ros1 is not None and not getattr(ros1, "motion_ready", True))
                    or "is busy" in msg_low
                    or "warming up" in msg_low
                    or "transition is busy" in msg_low
                ):
                    raise _TransientLeaseError(str(exc)) from exc
            raise

        primary_aid, _, generation, *_ = lease
        all_leases = dict(secondary_leases)
        all_leases[_PRIMARY_CHANNEL] = primary_aid
        # Atomically check pause/stop fence and commit all three leases under ONE lock
        # so preempt()/pause()/mark_paused() cannot slip between check and commit.
        with self._lock:
            is_fenced = (
                self._paused
                or not self._running
                or self._epoch != getattr(self.bundle, "_stop_epoch", 0)
                or (expected_session is not None and self._session != expected_session)
            )
            superseded = (not published_initial) or is_fenced
            if not superseded:
                self._leases = all_leases
                self._generation = generation
        if superseded:
            # Never call _hold() when superseded: preempt()/pause() already held & released,
            # and another card (e.g. leg.move_joints) may already own /lb_leg_traj.
            if not is_fenced and skip_reason == "baseline_unavailable":
                self._finish_lease_map(all_leases, "cancelled")
                raise _TransientLeaseError("measured 20-DoF joint baseline unavailable")
            self._finish_lease_map(all_leases, "preempted")
            raise InterruptedError("whole_body_servo superseded during start_motion")

    def _check_live_ownership(
        self,
        leases: dict[str, str],
        epoch: int,
        generation: object,
    ) -> None:
        """Check live ownership outside self._lock to preserve lock order: tracker.lock -> _pub_lock -> _lock."""
        if self._dry_run:
            return
        if epoch != getattr(self.bundle, "_stop_epoch", 0):
            raise InterruptedError("whole_body_servo superseded by stop")
        if not leases:
            return
        tracker = getattr(self.bundle, "tracker", None)
        if tracker is not None and hasattr(tracker, "current"):
            t_lock = getattr(tracker, "lock", None)
            if t_lock is not None:
                with t_lock:
                    for ch, aid in leases.items():
                        if not tracker.current(ch, aid):
                            raise InterruptedError(f"whole_body_servo ownership on {ch} was cancelled")
            else:
                for ch, aid in leases.items():
                    if not tracker.current(ch, aid):
                        raise InterruptedError(f"whole_body_servo ownership on {ch} was cancelled")
        state = getattr(self.bundle, "state", None)
        if state is not None and hasattr(state, "require_motion"):
            state.require_motion((CARD_CONTROL_MODE,))
        ros1 = getattr(self.bundle, "ros1", None)
        if ros1 is not None and generation is not None:
            conn = getattr(ros1, "connection", None)
            if conn is not None and conn != (True, generation):
                raise ConnectionError("ROS 1 connection changed during whole_body_servo")

    def tool(self) -> dict:
        resources = [g["resource"] for g in _GROUPS]
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Kuavo 5-W 20-DoF 上下身及头部统一伺服（单 ControlSink 50 Hz 单锁同拍拆分："
                "0..3 腿腰 → /lb_leg_traj，4..17 双臂 → /kuavo_arm_traj，18..19 头部 → /robot_head_motion_data；"
                "隐式发布 latched URDF，无需 model 卡；需显式接入 control/joint 绝对话题）。"
            ),
            "topic_in": [{"format": "control/joint", "desc": "接 spatial_action_sequence 等 20-DoF 关节位置流"}],
            "topic_out": [],
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["pause", "resume"]},
                },
                "x-resource": resources,
                "x-is-dangerous": True,
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause"},
                    "on_interrupt_all": {"action": "pause"},
                },
                "x-action-params": {
                    "pause": {
                        "params": [],
                        "description": "暂停 20-DoF 伺服、保持当前姿态并释放通道租约",
                    },
                    "resume": {
                        "params": [],
                        "description": "在重新校验实测基线与关节限位后恢复 20-DoF 伺服",
                    },
                },
            },
        }

    def dispatch(self, action: str, args: dict | None = None) -> dict | None:
        args = dict(args or {})
        try:
            if action == "info":
                return self._info()
            if action == "start":
                return self._start(args)
            if action == "stop":
                return self._stop()
            if action == "pause":
                return self._pause()
            if action == "resume":
                return self._resume()
            return {
                "state": "error",
                "error": f"unknown action: {action!r}; allowed: start, stop, info, pause, resume",
            }
        except Exception as exc:
            return {"state": "error", "error": _safe_err(exc)}

    def _info(self) -> dict:
        if not self._urdf_pub.published:
            self._urdf_pub.ensure_published(self.node)
        leg_b, arm_b, head_b = self._get_verified_bounds()
        limits_verified = bool(leg_b and arm_b and head_b)
        ros1 = getattr(self.bundle, "ros1", None)
        ros1_connected = bool(getattr(ros1, "connection", (False, 0))[0]) if ros1 is not None else False
        ownership_fn = getattr(self.bundle, "control_ownership", None)
        control_ownership = ownership_fn() if callable(ownership_fn) else None
        with self._lock:
            out = {
                "state": "idle" if not self._running else ("paused" if self._paused else "running"),
                "running": self._running and not self._paused,
                "connected": self._running and (self._dry_run or ros1_connected),
                "paused": self._running and self._paused,
                "dry_run": self._dry_run,
                "limits_verified": limits_verified,
                "urdf_topic": self._urdf_topic,
                "urdf_published": self._urdf_pub.published,
                "input_topic": self._input_topic or None,
                "active_leases": sorted(self._leases.keys()),
                "applied_count": self._applied_count,
                "hold_count": self._hold_count,
                "holding": bool(self._sink.stats().get("holding", False)) if self._sink is not None else False,
                "hold_frame_policy": "mechanical_stop_clamped_measured_pose",
                "stood_down": bool(self._sink.stats().get("stood_down", False)) if self._sink is not None else False,
                "last_outcome": dict(self._last_outcome) if self._last_outcome else None,
            }
            if control_ownership is not None:
                out["control_ownership"] = control_ownership
            if self._urdf_pub.last_error:
                out["urdf_error"] = self._urdf_pub.last_error
            if self._error:
                out["error"] = self._error
        if limits_verified or self._dry_run:
            out["control_interface"] = build_descriptor(
                leg_b,
                arm_b,
                head_b,
                expected_hz=self._expected_hz,
                torso_max_speed_rad_s=self._torso_max_speed,
                arm_max_speed_rad_s=self._arm_max_speed,
                head_max_speed_rad_s=self._head_max_speed,
                urdf_topic=self._urdf_topic,
                dry_run=self._dry_run,
            )
        return out

    def _start(self, args: dict) -> dict:
        with self._start_lock:
            return self._start_serialized(args)

    def _start_serialized(self, args: dict) -> dict:
        topic = str(args.get("input_topic") or "").strip()
        if not topic.startswith("/") or len(topic) <= 1:
            return {
                "state": "error",
                "error": "whole_body_servo requires an explicit absolute input_topic (no flying wires)",
            }
        with self._lock:
            start_stop_gen = self._stop_gen
            if self._running:
                if topic != self._input_topic:
                    return {"state": "error", "error": "stop before changing input_topic"}
                return {
                    "state": "ready",
                    "stream_state": "paused" if self._paused else "running",
                    "input_topic": topic,
                    "dof": DOF,
                    "urdf_topic": self._urdf_topic,
                }

        if not self._dry_run:
            state = getattr(self.bundle, "state", None)
            if state is not None and hasattr(state, "require_motion_enabled"):
                try:
                    state.require_motion_enabled()
                except Exception as exc:
                    return {"state": "error", "error": _safe_err(exc)}

        leg_b, arm_b, head_b = self._get_verified_bounds(refresh=True)
        if not (leg_b and arm_b and head_b) and not self._dry_run:
            return {
                "state": "error",
                "error": "verified leg, arm, and URDF head joint bounds are unavailable (fail-closed)",
            }

        q0 = self._measured_q20()
        if q0 is None and not self._dry_run:
            return {
                "state": "error",
                "error": "fresh measured 20-DoF joint baseline unavailable (fail-closed)",
            }

        if not self._dry_run and (self.node is None or not hasattr(self.node, "create_subscription")):
            return {
                "state": "error",
                "error": "ROS 2 node unavailable for input_topic subscription (fail-closed)",
            }

        desc = build_descriptor(
            leg_b,
            arm_b,
            head_b,
            expected_hz=self._expected_hz,
            torso_max_speed_rad_s=self._torso_max_speed,
            arm_max_speed_rad_s=self._arm_max_speed,
            head_max_speed_rad_s=self._head_max_speed,
            urdf_topic=self._urdf_topic,
            dry_run=self._dry_run,
        )
        if q0 is not None and not self._dry_run:
            oob = _check_baseline_in_bounds(q0, desc, head_baseline_bounds=self._head_baseline_bounds)
            if oob is not None:
                return {"state": "error", "error": oob}
        sink = ControlSink(
            desc,
            apply=self._apply,
            on_watchdog=self._on_watchdog_hold,
            hold_on_command_expiry=True,
            require_observation=True,
        )
        if q0 is not None:
            sink.rebase(_pull_head_pitch_inward(q0))
        self._urdf_pub.ensure_published(self.node)

        defer_control = bool(self._tracker_busy_channels())
        # Create subscription BEFORE committing _running=True so a subscription error
        # never leaves the card falsely reporting running with no input.
        new_sub = None
        new_gen = self._sub_generation + 1
        if self.node is not None and hasattr(self.node, "create_subscription"):
            from std_msgs.msg import String
            new_sub = self.node.create_subscription(
                String,
                topic,
                lambda msg, g=new_gen: self._on_ros_msg(msg, g),
                _qos_best_effort(),
            )
        # Allocate a fresh per-session stop_ev so a slow previous worker can never be un-cancelled.
        worker_stop_ev = threading.Event()
        stopped_during_start = False
        with self._lock:
            if self._stop_gen != start_stop_gen:
                stopped_during_start = True
            else:
                self._input_topic = topic
                self._sink = sink
                self._running = True
                self._paused = defer_control
                self._pending_cmd = None
                self._error = None
                self._last_outcome = None
                self._last_tick_verdict = None
                self._session += 1
                self._epoch = getattr(self.bundle, "_stop_epoch", 0)
                self._sub_generation = new_gen
                self._sub = new_sub
                self._stop_ev = worker_stop_ev
                self._worker = threading.Thread(
                    target=self._loop,
                    args=(worker_stop_ev,),
                    name="kuavo-whole-body-servo",
                    daemon=True,
                )
                self._worker.start()
        if stopped_during_start:
            if new_sub is not None and self.node is not None and hasattr(self.node, "destroy_subscription"):
                try:
                    self.node.destroy_subscription(new_sub)
                except Exception:
                    pass
            return {"state": "idle", "error": "whole_body_servo stopped during start"}

        out = {
            "state": "ready",
            "stream_state": "paused" if defer_control else "running",
            "input_topic": topic,
            "dof": DOF,
            "urdf_topic": self._urdf_topic,
        }
        if defer_control:
            out["message"] = "Input connected and paused; resume after the current motion finishes."
        return out

    def _mark_hold_uncertain(self, err: str) -> None:
        state = getattr(self.bundle, "state", None)
        if state is not None:
            try:
                state.motion_send_uncertain = True
                state.motion_blocked = True
            except Exception:
                pass
        with self._lock:
            self._error = err

    def _stand_down(
        self,
        *,
        was_live: bool,
        primary_aid: str | None,
        pause_reason: str,
        lease_reason: str,
        session: int | None,
        skip_hold: bool = False,
        always_pause_bundle: bool = False,
    ) -> str | None:
        """Hold (if live), pause bundle before releasing leases, then release tracker leases."""
        hold_err = None
        if was_live and not skip_hold:
            try:
                hold_err = self._hold(expected_session=session, allow_paused=True)
            except InterruptedError:
                hold_err = None
        # Pause bundle BEFORE releasing leases so device.py's tracker.current(*expected)
        # guard recognizes this card as the active primary owner; bundle.pause() cancels
        # all leases via tracker.cancel_all() and calls mark_paused(), so only release
        # leases directly when bundle.pause() was not invoked.
        paused_bundle = False
        if (always_pause_bundle or hold_err) and primary_aid is not None and hasattr(self.bundle, "pause"):
            try:
                self.bundle.pause(
                    pause_reason,
                    status="error",
                    expected=(_PRIMARY_CHANNEL, primary_aid),
                )
                paused_bundle = True
            except Exception:
                pass
        if session is not None and not paused_bundle:
            self._release_leases("error" if hold_err else lease_reason, expected_session=session)
        return hold_err

    def _stop(self) -> dict:
        with self._lock:
            self._stop_gen += 1
            was_live = self._running and not self._paused and bool(self._leases)
            primary_aid = self._leases.get(_PRIMARY_CHANNEL)
            self._running = False
            self._paused = False
            self._session += 1
            stop_session = self._session
            self._sub_generation += 1
            self._stop_ev.set()
            worker = self._worker
            self._worker = None
            sub = self._sub
            self._sub = None
            self._input_topic = ""
            self._sink = None
            self._pending_cmd = None
        if worker is not None and worker.is_alive():
            worker.join(timeout=2.0)
        hold_err = self._stand_down(
            was_live=was_live,
            primary_aid=primary_aid,
            pause_reason="whole_body_servo_stop_hold_failed",
            lease_reason="stopped",
            session=stop_session,
        )
        if sub is not None and self.node is not None and hasattr(self.node, "destroy_subscription"):
            try:
                self.node.destroy_subscription(sub)
            except Exception:
                pass
        self._urdf_pub.destroy(self.node)
        if hold_err:
            state = getattr(self.bundle, "state", None)
            return {
                "state": "error",
                "error": hold_err,
                "motion_send_uncertain": bool(getattr(state, "motion_send_uncertain", False)),
            }
        return {"state": "idle"}

    def _pause(self) -> dict:
        with self._lock:
            if not self._running:
                return {"state": "idle"}
            was_live = not self._paused and bool(self._leases)
            primary_aid = self._leases.get(_PRIMARY_CHANNEL)
            self._paused = True
            self._pending_cmd = None
            self._session += 1
            pause_session = self._session
        hold_err = self._stand_down(
            was_live=was_live,
            primary_aid=primary_aid,
            pause_reason="whole_body_servo_pause_hold_failed",
            lease_reason="paused",
            session=pause_session,
        )
        if hold_err:
            state = getattr(self.bundle, "state", None)
            return {
                "state": "error",
                "error": hold_err,
                "motion_send_uncertain": bool(getattr(state, "motion_send_uncertain", False)),
            }
        return {"state": "paused"}

    def _resume(self) -> dict:
        with self._lock:
            if not self._running or self._sink is None:
                return {"state": "error", "error": "whole_body_servo is not running"}
            if not self._paused:
                return {"state": "running"}
        if not self._dry_run:
            state = getattr(self.bundle, "state", None)
            if state is not None and hasattr(state, "require_motion_enabled"):
                try:
                    state.require_motion_enabled()
                except Exception as exc:
                    return {"state": "error", "error": _safe_err(exc)}
        busy = self._tracker_busy_channels()
        if busy:
            return {"state": "error", "error": f"channels busy: {', '.join(busy)}; stop current action first"}

        q0 = self._measured_q20()
        if q0 is None and not self._dry_run:
            return {
                "state": "error",
                "error": "measured 20-DoF joint baseline unavailable (fail-closed)",
            }

        leg_b, arm_b, head_b = self._get_verified_bounds(refresh=True)
        if not self._dry_run and not (leg_b and arm_b and head_b):
            return {
                "state": "error",
                "error": "verified leg/arm/head joint bounds unavailable (fail-closed)",
            }
        desc = build_descriptor(
            leg_b,
            arm_b,
            head_b,
            expected_hz=self._expected_hz,
            torso_max_speed_rad_s=self._torso_max_speed,
            arm_max_speed_rad_s=self._arm_max_speed,
            head_max_speed_rad_s=self._head_max_speed,
            urdf_topic=self._urdf_topic,
            dry_run=self._dry_run,
        )
        if q0 is not None and not self._dry_run:
            oob = _check_baseline_in_bounds(q0, desc, head_baseline_bounds=self._head_baseline_bounds)
            if oob is not None:
                return {"state": "error", "error": oob}
        new_sink = ControlSink(
            desc,
            apply=self._apply,
            on_watchdog=self._on_watchdog_hold,
            hold_on_command_expiry=True,
            require_observation=True,
        )
        if q0 is not None:
            new_sink.rebase(_pull_head_pitch_inward(q0))

        with self._lock:
            if not self._running or self._sink is None:
                return {"state": "error", "error": "whole_body_servo is not running"}
            if self.node is None or self._sub is None:
                return {"state": "error", "error": "whole_body_servo subscription unavailable"}
            self._sink = new_sink
            self._paused = False
            self._error = None
            self._pending_cmd = None
            self._session += 1
            self._epoch = getattr(self.bundle, "_stop_epoch", 0)
        return {"state": "running"}

    def mark_paused(self) -> None:
        """Called under tracker.lock by bundle.pause(); relies on /enable_control=False."""
        # Acquire _pub_lock so no in-flight tick can publish after bundle.pause()
        # sends zero_head() / /enable_control=False. Lock order: tracker.lock -> _pub_lock -> _lock.
        with self._pub_lock:
            with self._lock:
                if self._running:
                    self._paused = True
                self._pending_cmd = None
                self._session += 1
                self._leases.clear()
                self._generation = None

    def preempt(self) -> None:
        """Called by explicit arm/leg/head commands to hold and release ownership cleanly."""
        with self._lock:
            if not self._running or self._paused:
                return
            was_live = bool(self._leases)
            primary_aid = self._leases.get(_PRIMARY_CHANNEL)
            self._paused = True
            self._pending_cmd = None
            self._session += 1
            preempt_session = self._session
        hold_err = self._stand_down(
            was_live=was_live,
            primary_aid=primary_aid,
            pause_reason="whole_body_servo_preempt_hold_failed",
            lease_reason="preempted",
            session=preempt_session,
        )
        if hold_err:
            raise RuntimeError(f"whole_body_servo hold failed: {hold_err}")

    def close(self) -> None:
        self._stop()

    # ── Streaming & Hardware Apply ───────────────────────────────────────────

    def _on_ros_msg(self, msg, generation: int | None = None) -> None:
        raw = getattr(msg, "data", "")
        if not isinstance(raw, str) or len(raw) > MAX_MSG_BYTES:
            return
        try:
            payload = json.loads(raw)
        except Exception:
            return
        if not isinstance(payload, dict):
            return
        with self._lock:
            if (
                self._running
                and not self._paused
                and (generation is None or generation == self._sub_generation)
            ):
                self._pending_cmd = payload

    def _loop(self, stop_ev: threading.Event) -> None:
        period = 1.0 / self._expected_hz
        next_t = time.monotonic() + period
        while not stop_ev.wait(max(0.0, next_t - time.monotonic())):
            now_t = time.monotonic()
            next_t += period
            if next_t < now_t:
                next_t = now_t + period
            with self._lock:
                if not self._running or self._paused or self._sink is None:
                    continue
                if self._epoch != getattr(self.bundle, "_stop_epoch", 0):
                    # bundle.pause() is the sole incrementer of _stop_epoch and cancels all
                    # tracker leases immediately, so clearing _leases here leaves no stale lease.
                    self._paused = True
                    self._pending_cmd = None
                    self._leases.clear()
                    self._generation = None
                    continue
                sink = self._sink
                session = self._session
                cmd = self._pending_cmd
                self._pending_cmd = None
            try:
                if cmd is not None:
                    was_holding = bool(sink.stats().get("holding", False))
                    with self._lock:
                        need_lease = (
                            not self._dry_run
                            and not self._leases
                            and self._session == session
                        )
                    if (
                        need_lease
                        and cmd.get("schema") == "motus.control/1"
                        and cmd.get("mode") == "joint_position"
                    ):
                        self._acquire_leases(expected_session=session)
                    outcome = sink.submit(cmd)
                    resumed = was_holding and outcome.applied
                    with self._lock:
                        if self._session == session:
                            rec = {
                                "verdict": outcome.verdict.value,
                                "reason": outcome.reason,
                            }
                            if resumed:
                                rec["resumed_from_hold"] = True
                            self._last_outcome = rec
                    if resumed:
                        with self._lock:
                            if self._session == session:
                                self._last_tick_verdict = None
                        _log("resumed from watchdog hold")
                with self._lock:
                    should_tick = self._sink is sink and not self._paused and self._session == session
                if should_tick:
                    self._tick_session = session
                    try:
                        tick_out = sink.tick()
                    finally:
                        self._tick_session = None
                    if tick_out is not None:
                        prev_tick_verdict = None
                        with self._lock:
                            if self._session == session:
                                prev_tick_verdict = self._last_tick_verdict
                                self._last_tick_verdict = tick_out.verdict.value
                                self._last_outcome = {
                                    "verdict": tick_out.verdict.value,
                                    "reason": tick_out.reason,
                                }
                        if tick_out.verdict.value != prev_tick_verdict:
                            _log(f"tick verdict={tick_out.verdict.value} reason={tick_out.reason}")
                check_snap = None
                with self._lock:
                    if self._sink is sink and not self._paused and self._session == session and self._leases:
                        check_snap = (dict(self._leases), self._epoch, self._generation)
                if check_snap is not None:
                    self._check_live_ownership(*check_snap)
            except _TransientLeaseError as exc:
                # Transient pre-lease contention or sensor gap: drop this command without pausing
                # the card so subsequent frames recover automatically once the channel clears.
                with self._lock:
                    if self._session == session:
                        self._last_outcome = {
                            "verdict": "dropped",
                            "reason": _safe_err(exc),
                        }
            except InterruptedError as exc:
                release_session = None
                with self._lock:
                    if self._session == session:
                        self._error = _safe_err(exc)
                        self._paused = True
                        self._pending_cmd = None
                        self._session += 1
                        release_session = self._session
                if release_session is not None:
                    self._release_leases("preempted", expected_session=release_session)
            except Exception as exc:
                primary_aid = None
                had_leases = False
                release_session = None
                with self._lock:
                    if self._session == session:
                        self._error = _safe_err(exc)
                        primary_aid = self._leases.get(_PRIMARY_CHANNEL)
                        had_leases = bool(self._leases)
                        self._paused = True
                        self._pending_cmd = None
                        self._session += 1
                        release_session = self._session
                already_paused = bool(getattr(exc, "_bundle_paused", False))
                self._stand_down(
                    was_live=had_leases,
                    primary_aid=None if already_paused else (getattr(exc, "action_id", None) or primary_aid),
                    pause_reason="whole_body_servo_failure",
                    lease_reason="error",
                    session=release_session,
                    skip_hold=bool(getattr(exc, "_hold_attempted", False)),
                    always_pause_bundle=not already_paused,
                )

    def _publish_atomic(
        self,
        values_rad: list[float],
        *,
        expected_session: int | None = None,
        allow_paused: bool = False,
        count_as_applied: bool = True,
    ) -> None:
        if len(values_rad) != DOF:
            raise ValueError(f"expected {DOF} joint values, got {len(values_rad)}")
        leg_deg = [math.degrees(float(v)) for v in values_rad[:TORSO_DOF]]
        arm_deg = [math.degrees(float(v)) for v in values_rad[TORSO_DOF : TORSO_DOF + ARM_DOF]]
        head_deg = [math.degrees(float(v)) for v in values_rad[TORSO_DOF + ARM_DOF :]]
        with self._pub_lock:
            if expected_session is not None:
                with self._lock:
                    if (not allow_paused and (not self._running or self._paused)) or self._session != expected_session:
                        raise InterruptedError("whole_body_servo publish superseded by pause/stop")
            if self._dry_run:
                with self._lock:
                    if count_as_applied:
                        self._applied_count += 1
                    else:
                        self._hold_count += 1
                return
            ros1 = getattr(self.bundle, "ros1", None)
            if ros1 is None:
                raise RuntimeError("ROS 1 bridge unavailable")
            # Lock-serialized sequential dispatch across the 3 ROS 1 topics at full 50 Hz;
            # if the bridge drops mid-tick, the exception escalates to bundle.pause() + motion_send_uncertain.
            # On steady-state frames (count_as_applied=True):
            # - Only publish channels whose target actually changed (> 1e-4 deg) so arm-only
            #   motion never spams /lb_leg_traj or /robot_head_motion_data while gentle S-curve
            #   ramps still stream smoothly.
            # - Publish /lb_leg_traj with velocity=[] matching the existing leg card (device.py);
            #   Kuavo default quickMode=0 (MobileManipulatorReferenceManager) ignores velocity and
            #   500 Hz real-machine A/B tests on #026 confirmed quickMode=0 is 2x smoother than quickMode=1.
            # - Hold/baseline frames (force_all=True) flush all 3 channels immediately.
            cur_session = self._session if expected_session is None else expected_session
            prev = self._last_pub_deg
            force_all = (not count_as_applied) or (prev is None) or (prev[0] != cur_session)
            eps_deg = 1e-4
            pub_leg = force_all or any(abs(a - b) > eps_deg for a, b in zip(leg_deg, prev[1]))
            pub_arm = force_all or any(abs(a - b) > eps_deg for a, b in zip(arm_deg, prev[2]))
            pub_head = force_all or any(abs(a - b) > eps_deg for a, b in zip(head_deg, prev[3]))
            if pub_leg:
                ros1.publish(
                    "/lb_leg_traj",
                    "sensor_msgs/JointState",
                    {
                        "header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""},
                        "name": [f"joint{i}" for i in range(1, TORSO_DOF + 1)],
                        "position": leg_deg,
                        "velocity": [],
                        "effort": [],
                    },
                )
            if pub_arm:
                ros1.publish(
                    "/kuavo_arm_traj",
                    "sensor_msgs/JointState",
                    {
                        "header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""},
                        "name": [f"joint{i}" for i in range(1, ARM_DOF + 1)],
                        "position": arm_deg,
                        "velocity": [],
                        "effort": [],
                    },
                )
            if pub_head:
                ros1.publish(
                    "/robot_head_motion_data",
                    "kuavo_msgs/robotHeadMotionData",
                    {"joint_data": head_deg},
                )
            self._last_pub_deg = (
                cur_session,
                leg_deg if pub_leg else prev[1],
                arm_deg if pub_arm else prev[2],
                head_deg if pub_head else prev[3],
            )
            with self._lock:
                if count_as_applied:
                    if pub_leg or pub_arm or pub_head:
                        self._applied_count += 1
                else:
                    self._hold_count += 1

    def _apply(self, values, gripper=None) -> None:
        vals = list(values)
        with self._lock:
            if not self._running or self._paused:
                raise InterruptedError("whole_body_servo superseded by pause/stop")
            session = self._session
            need_lease = not self._dry_run and not self._leases
        if self._dry_run:
            self._publish_atomic(vals, expected_session=session)
            return
        if need_lease:
            raise RuntimeError("whole_body_servo leases not acquired before _apply")
        with self._lock:
            check_snap = (dict(self._leases), self._epoch, self._generation)
        self._check_live_ownership(*check_snap)
        self._publish_atomic(vals, expected_session=session)

    def _on_watchdog_hold(self) -> None:
        """ControlSink watchdog/expiry hook: fenced by worker session; escalate failed holds."""
        if self._tick_session is None:
            raise InterruptedError("whole_body_servo watchdog hold invoked outside worker tick")
        err = self._hold(expected_session=self._tick_session)
        if err:
            exc = RuntimeError(err)
            exc._hold_attempted = True
            raise exc

    def _hold(self, *, expected_session: int | None = None, allow_paused: bool = False) -> str | None:
        """Publish one measured-pose hold frame clamped to head mechanical stops (+/-25 deg).

        Rebases ControlSink to the pulled-in soft bound (+/-22 deg) so subsequent inward
        commands never deadlock. Only marks ``motion_send_uncertain`` when an actual ROS 1
        publish raises.
        """
        q = self._measured_q20()
        if q is None:
            if self._dry_run:
                return None
            err = "hold skipped: fresh measured 20-DoF joint feedback unavailable"
            with self._lock:
                self._error = err
            return err
        with self._lock:
            if expected_session is not None and self._session != expected_session:
                raise InterruptedError("whole_body_servo hold superseded by session change")
            sink = self._sink
        q_hold = _clamp_head_pitch_mechanical(q)
        try:
            self._publish_atomic(q_hold, expected_session=expected_session, allow_paused=allow_paused, count_as_applied=False)
            if sink is not None:
                sink.rebase(_pull_head_pitch_inward(q_hold))
            return None
        except InterruptedError:
            raise
        except Exception as exc:
            err = f"hold publish failed: {_safe_err(exc)}"
            with self._lock:
                self._error = err
            self._mark_hold_uncertain(err)
            return err

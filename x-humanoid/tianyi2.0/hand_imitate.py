"""天轶 Inspire 双手视觉跟随。采集时间用 Unix 秒，节流与遮挡宽限用单调时钟。"""
from __future__ import annotations

import json
import math
import threading
import time
from collections import deque
from copy import deepcopy
from dataclasses import dataclass, fields
from uuid import uuid4

from common.control import ControlSink, parse_descriptor
from device import (
    FINGER_NAMES,
    HAND_MAX_VELOCITY,
    _LATEST_RELIABLE_QOS,
    _inspire_hand_command,
    _inspire_hand_state_to_closure,
)

POSE_INPUT_CONTRACT = {
    "id": "motus.pose2d.timestamped/2",
    "format": "sensor/pose2d",
    "required": ["persons", "image_stamp"],
    "image_stamp": "finite positive Unix camera capture seconds; same host clock (no publish-time fallback)",
    "hand_image_stamp": "per-person {left, right} capture seconds matching image_stamp (cached/held hands are ignored)",
    "hands": "59 keypoints: body17, left21, right21",
    "visibility": "invisible, held, or edge-on hands hold their last position independently",
    "operator_binding": "confirm_motion locks control to one operator person_id until pause/resume re-confirms",
    "validation": "fresh camera-stamped pose2d stream + fresh hand feedback required; visible fresh bound hand gates motion",
}
OFFSETS = {"left": 17, "right": 38}
OPPOSITE = {"left": "right", "right": "left"}
HAND_RESOURCE = {"left": "hand_l", "right": "hand_r"}
MIN_PALM_WIDTH_RATIO = 0.22
VELOCITY_MARGIN = 0.9
# /inspire_hand/state publishes at ~24.8 Hz (~40 ms period); 300 ms (~7 periods)
# fails closed promptly before a stale rebase can overwrite another card's pose.
FEEDBACK_MAX_AGE_MS = 300


def _finite(x):
    return type(x) in (float, int) and abs(x) < math.inf


@dataclass(frozen=True)
class Settings:
    max_hz: float = 30.0
    expected_hz: float = 16.0
    ema_alpha: float = 0.90
    deadband: float = 0.025
    max_step: float = 0.20
    open_ref: float = 0.12
    fist_ref: float = 0.65
    thumb_bend_max: float = 0.95
    thumb_rotation_max: float = 0.75
    # Measured on Tianyi 2.0 (192.168.11.9):
    # - obs_age_ms p99 = 193 ms, capture_to_command_ms max = 253 ms -> max_obs_age_ms = 300 (matches servo.py).
    # - In joint_position mode, a missed frame already holds position immediately;
    #   watchdog_ms = 600 is the chosen hold-announce and arbitration-holder window
    #   for interactive human hand imitation.
    watchdog_ms: int = 600
    max_obs_age_ms: int = 300
    future_tolerance_ms: int = 50
    min_hand_visibility: float = 0.30
    feedback_max_age_ms: int = FEEDBACK_MAX_AGE_MS

    @property
    def step_limits(self):
        # Single source of truth for per-step travel: one max_hz period at the
        # shared conservative hand velocity ceiling, capped by max_step.
        return [min(self.max_step, HAND_MAX_VELOCITY / self.max_hz)] * 6

    def __post_init__(self):
        if not all(_finite(v) for v in vars(self).values()):
            raise ValueError("hand_imitate requires finite numeric settings")
        if not (self.max_hz > 0 and 0 < self.expected_hz <= self.max_hz
                and self.watchdog_ms >= 1 and self.max_obs_age_ms >= 1
                and self.feedback_max_age_ms >= 1
                and 0 <= self.future_tolerance_ms <= 500
                and 0 < self.ema_alpha <= 1 and 0 < self.max_step <= 1
                and 0 <= self.deadband < VELOCITY_MARGIN * min(self.step_limits)
                and 0 <= self.open_ref < self.fist_ref <= 1
                and 0 <= self.thumb_bend_max <= 1.0 and 0 <= self.thumb_rotation_max <= 0.85
                and 0 <= self.min_hand_visibility <= 1):
            raise ValueError("invalid hand_imitate rate, filter or calibration")

    def descriptor(self, side: str = "right"):
        if side not in ("left", "right", "both"):
            raise ValueError(f"invalid side: {side}")
        sides = ("left", "right") if side == "both" else (side,)
        joint_names = (
            list(FINGER_NAMES) if len(sides) == 1
            else [f"{s}_{name}" for s in sides for name in FINGER_NAMES]
        )
        upper_one = [1.0] * 4 + [self.thumb_bend_max, self.thumb_rotation_max]
        groups = [
            {
                "name": HAND_RESOURCE[s],
                "offset": 6 * i,
                "count": 6,
                "unit": "normalized",
                "resource": HAND_RESOURCE[s],
            }
            for i, s in enumerate(sides)
        ]
        return {
            "control_interface": "motus.control/1", "mode": "joint_position",
            "dof": 6 * len(sides), "joint_names": joint_names,
            "units": {"angle": "normalized"},
            "limits": {"lower": [0.0] * (6 * len(sides)),
                       "upper": upper_one * len(sides),
                       "max_velocity": [HAND_MAX_VELOCITY] * (6 * len(sides)),
                       "max_delta_per_step": list(self.step_limits) * len(sides)},
            "groups": groups,
            # Measured camera/head ~24 Hz, pose with hands ~16-24 Hz on Tianyi 2.0.
            "rate": {"max_hz": self.max_hz, "expected_hz": self.expected_hz,
                     "watchdog_ms": self.watchdog_ms, "max_obs_age_ms": self.max_obs_age_ms},
            "force_torque": None,
        }


def _unit(x):
    if not math.isfinite(x):
        raise ValueError("invalid geometry")
    return min(1.0, max(0.0, x))


def hand_target(hand, cfg):
    """21 个 (x,y[,visibility]) → HandPlugin 顺序的六维闭合度。"""
    if len(hand) != 21 or any(
        not isinstance(p, (list, tuple)) or len(p) < 2 or not all(map(_finite, p[:3]))
        for p in hand
    ):
        raise ValueError("invalid hand landmarks")
    if sum(p[2] if len(p) > 2 else 1 for p in hand) < 21 * cfg.min_hand_visibility:
        raise ValueError("low visibility")
    if (len(hand[0]) > 2 and hand[0][2] < cfg.min_hand_visibility) or (
        len(hand[9]) > 2 and hand[9][2] < cfg.min_hand_visibility
    ):
        raise ValueError("low palm visibility")
    pts = [p[:2] for p in hand]
    scale = math.dist(pts[0], pts[9])
    width = math.dist(pts[5], pts[17])
    if min(scale, width) < 1e-6:
        raise ValueError("degenerate palm")
    if width < MIN_PALM_WIDTH_RATIO * scale:
        raise ValueError("edge-on palm")

    def calibrated(curl):
        return _unit((curl - cfg.open_ref) / (cfg.fist_ref - cfg.open_ref))

    def joint_bend(p0, p1, p2):
        u, v = math.dist(p0, p1), math.dist(p1, p2)
        if min(u, v) < 1e-6:
            raise ValueError("degenerate finger")
        dot = sum((x - y) * (z - y) for x, y, z in zip(p0, p1, p2))
        cosine = dot / (u * v)
        if not math.isfinite(cosine):
            raise ValueError("invalid bend")
        return 1.0 - math.acos(max(-1.0, min(1.0, cosine))) / math.pi

    # 四指沿用近端关节角 + 指尖伸展比；大拇指按真实人手比例标定，避免张手时就饱和。
    result = []
    for i in (17, 13, 9, 5, 1):
        a, b, c, d = pts[i:i + 4]
        ab, bc = math.dist(a, b), math.dist(b, c)
        if min(ab, bc, math.dist(c, d)) < 1e-6:
            raise ValueError("degenerate finger")
        ratio = math.dist(a, d) / ab
        if i == 1:
            reach = math.dist(d, pts[17]) / scale
            mcp_bend = joint_bend(a, b, c)
            ip_bend = joint_bend(b, c, d)
            bend_cue = _unit((mcp_bend + ip_bend - 0.08) / 0.45)
            reach_cue = _unit((1.30 - reach) / 0.65)
            ext_cue = _unit((2.45 - ratio) / 0.85)
            curl = 0.50 * reach_cue + 0.40 * bend_cue + 0.10 * ext_cue
            result.append(cfg.thumb_bend_max * _unit(curl))
        else:
            bend = joint_bend(a, b, c)
            result.append(calibrated(0.6 * bend + 0.4 * _unit((2.2 - ratio) / 1.7)))

    # 拇指对掌旋转：按真实人手到掌心距离与指尖捏合距离标定（张手接近 0，握拳/OK/捏合拉开行程）。
    tip = pts[4]
    center = [sum(pts[i][j] for i in (0, 5, 9, 13, 17)) / 5 for j in (0, 1)]
    to_palm = math.dist(tip, center) / scale
    nearest = min(math.dist(tip, pts[i]) for i in (8, 12, 16, 20)) / scale
    opp_palm = _unit((1.12 - to_palm) / 0.62)
    opp_pinch = _unit((0.75 - nearest) / 0.55)
    result.append(cfg.thumb_rotation_max * max(opp_palm, opp_pinch))
    return result


class _Hand:
    """每侧独立准入，静止手的有效观测也喂看门狗，死区内不写硬件。"""

    def __init__(self, side, publisher, cfg, clock=time.monotonic, wall_clock=time.time):
        self.side = side
        self.publisher = publisher
        self.cfg = cfg
        self._clock = clock
        self._wall_clock = wall_clock
        self.sink = ControlSink(
            cfg.descriptor(side), self._apply, on_watchdog=self._hold,
            clock=lambda: int(self._clock() * 1000),
            wall_clock=lambda: int(self._wall_clock() * 1000),
            require_observation=True,
            future_tolerance_ms=int(cfg.future_tolerance_ms),
        )
        self.last = None
        self.ema = None
        self.commands = self.seq = 0
        self.last_sample = -math.inf
        self.last_sink_ms = None
        self.last_command_ms = None
        self.peak_velocity = [0.0] * 6
        self.counters = {"throttled": 0, "deadband": 0, "hand_missing": 0}
        self.capture_to_command_ms = deque(maxlen=256)
        # Hardware JointState feedback on domain 0 (/inspire_hand/state/{side}_hand).
        # Measured on 192.168.11.9: x86 motion-board header.stamp leads Jetson by
        # ~182.5 s, so freshness uses local monotonic receipt time (matching servo.py
        # and HandStatePlugin).
        self.feedback = None
        self.feedback_seen = -math.inf
        self.needs_rebase = True

    def observe_state(self, msg, now=None):
        closure = _inspire_hand_state_to_closure(msg)
        if closure is None:
            return False
        self.feedback = closure
        self.feedback_seen = self._clock() if now is None else now
        return True

    def measured_baseline(self, now=None):
        if self.feedback is None:
            return None
        current = self._clock() if now is None else now
        if (current - self.feedback_seen) * 1000 > self.cfg.feedback_max_age_ms:
            return None
        return list(self.feedback)

    def rebase(self, measured):
        self.sink.rebase(measured)
        self.last = tuple(measured)
        self.ema = list(measured)
        self.needs_rebase = False

    def _hold(self):
        self.ema = None
        self.last_sink_ms = None
        self.needs_rebase = True

    def _apply(self, values, gripper):
        if self.last == values:
            return
        self.publisher.publish(_inspire_hand_command([100 * x for x in values]))
        self.last = values
        self.commands += 1
        self.last_command_ms = int(self._wall_clock() * 1000)

    def submit(self, target, cmd_stamp_ms, obs_stamp_ms, now):
        if now - self.last_sample < 1 / self.cfg.max_hz - 1e-6:
            self.counters["throttled"] += 1
            return ""
        if self.needs_rebase:
            measured = self.measured_baseline(now)
            if measured is None:
                return "missing or stale hand feedback"
            self.rebase(measured)
        alpha = self.cfg.ema_alpha
        ema = target if self.ema is None else [
            a + alpha * (b - a) for a, b in zip(self.ema, target)
        ]
        # Smooth inside the descriptor's per-step ceiling with a 10% margin against
        # integer-ms dt truncation in ControlSink. Silence does not accumulate
        # budget, and step 1 / post-hold recovery starts at one period.
        now_ms = int(now * 1000)
        period_scale = (
            1.0 if self.last_sink_ms is None
            else min(1.0, max(0.0, (now_ms - self.last_sink_ms) / 1000.0) * self.cfg.max_hz)
        )
        slewed = [
            old + max(-delta, min(delta, new - old))
            for old, new, limit in zip(self.last, ema, self.sink.descriptor.max_delta_per_step)
            for delta in (VELOCITY_MARGIN * limit * period_scale,)
        ]
        values = [
            old if abs(new - old) < self.cfg.deadband else new
            for old, new in zip(self.last, slewed)
        ]
        self.seq += 1
        before = self.commands
        prev_values = self.last
        prev_sink_ms = self.last_sink_ms
        was_holding = bool(self.sink.stats().get("holding"))
        outcome = self.sink.submit({
            "schema": "motus.control/1", "mode": "joint_position", "dof": 6,
            "values": values, "source": "tianyi_hand_imitate", "priority": 50,
            "seq": self.seq, "stamp_ms": cmd_stamp_ms, "obs_stamp_ms": obs_stamp_ms,
            "ttl_ms": int(self.cfg.max_obs_age_ms),
        })
        if outcome.applied:
            after_ms = int(self._clock() * 1000)
            self.ema, self.last_sample, self.last_sink_ms = ema, now, after_ms
            if before == self.commands:
                self.counters["deadband"] += 1
            else:
                if prev_sink_ms is not None and after_ms > prev_sink_ms and self.last is not None:
                    dt_s = (after_ms - prev_sink_ms) / 1000.0
                    for idx, (old, new) in enumerate(zip(prev_values, self.last)):
                        vel = abs(new - old) / dt_s
                        if vel > self.peak_velocity[idx]:
                            self.peak_velocity[idx] = vel
                self.capture_to_command_ms.append(
                    round(self._wall_clock() * 1000 - obs_stamp_ms, 2))
            return "resumed after watchdog" if was_holding else ""
        return outcome.reason


class _Stream:
    def __init__(self, topic, side, mirror, cfg, clock=time.monotonic, wall_clock=time.time):
        self.topic, self.side, self.mirror, self.cfg = topic, side, mirror, cfg
        self._clock = clock
        self._wall_clock = wall_clock
        self.sides = tuple(OFFSETS) if side == "both" else (side,)
        self.state = "ready"
        self.sub = self.pub = None
        self.attached_core = False
        self.attached_tianyi = False
        self.hands = {}
        self.person_id = None
        self.confirmed_person_id = None
        self.stream_stamp = None
        self.input_error = "waiting for pose2d"
        self.hand_error = ""
        self.ages = deque(maxlen=256)
        self.rejects = deque(maxlen=10)
        self.reject_counts = {}

    def record_event(self, reason):
        self.reject_counts[reason] = self.reject_counts.get(reason, 0) + 1
        if not self.rejects or self.rejects[-1] != reason:
            self.rejects.append(reason)

    def open(self, ros, callback, tick, on_state):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        if ros.ctx_core is None or ros.ctx_tianyi is None:
            raise RuntimeError("missing ROS domain context")
        suffix = uuid4().hex[:12]
        self.sub = Node("tianyi_hand_sub_" + suffix, context=ros.ctx_core)
        self.pub = Node("tianyi_hand_pub_" + suffix, context=ros.ctx_tianyi)
        for side in self.sides:
            # Depth-1 RELIABLE on streaming hand control and feedback prevents
            # stale finger targets from queueing 10 deep under subscriber lag.
            publisher = self.pub.create_publisher(
                JointState, f"/inspire_hand/ctrl/{side}_hand", _LATEST_RELIABLE_QOS)
            self.hands[side] = _Hand(side, publisher, self.cfg, self._clock, self._wall_clock)
            self.pub.create_subscription(
                JointState, f"/inspire_hand/state/{side}_hand",
                lambda msg, s=side: on_state(s, msg), _LATEST_RELIABLE_QOS)
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=1,
                         history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
        self.sub.create_subscription(String, self.topic, callback, qos)
        self.sub.create_timer(self.cfg.watchdog_ms / 2000, tick)
        ros.executor_core.add_node(self.sub)
        self.attached_core = True
        ros.executor_tianyi.add_node(self.pub)
        self.attached_tianyi = True

    def close(self, ros):
        self.state = "idle"
        try:
            if self.sub is not None:
                try:
                    if self.attached_core:
                        ros.executor_core.remove_node(self.sub)
                finally:
                    self.sub.destroy_node()
        finally:
            if self.pub is not None:
                try:
                    if self.attached_tianyi:
                        ros.executor_tianyi.remove_node(self.pub)
                finally:
                    self.pub.destroy_node()

    def ready(self):
        if self.input_error or self.stream_stamp is None:
            return False
        age = (self._wall_clock() - self.stream_stamp) * 1000
        return -self.cfg.future_tolerance_ms <= age <= self.cfg.max_obs_age_ms

    def select(self, persons, frame_stamp, wall):
        candidates = []
        body_only = False
        held_hand = False
        missing_hand_stamp = False
        other_person_seen = False
        locked = self.confirmed_person_id if self.state == "running" else None
        for person in persons:
            if not isinstance(person, dict):
                continue
            if not isinstance(person.get("keypoints"), list):
                body_only = True
                continue
            points = person["keypoints"]
            if len(points) < 59:
                body_only = True
                continue
            hand_stamps = person.get("hand_image_stamp")
            if not isinstance(hand_stamps, dict):
                missing_hand_stamp = True
                continue
            targets = {}
            stamps = {}
            hand_scale = 0.0
            for side in self.sides:
                src_side = OPPOSITE[side] if self.mirror else side
                offset = OFFSETS[src_side]
                try:
                    slice_pts = points[offset:offset + 21]
                    target = hand_target(slice_pts, self.cfg)
                except (ValueError, OverflowError):
                    continue
                if src_side not in hand_stamps:
                    # Producer (phanthymotus#566) omits a side when that hand has
                    # no fresh decode on this frame — treat as soft occlusion/hold
                    # so single-side streams stay ready and hold pose cleanly.
                    held_hand = True
                    continue
                hs = hand_stamps.get(src_side)
                if not _finite(hs) or hs <= 0:
                    missing_hand_stamp = True
                    continue
                if hs < frame_stamp - 1e-6 or (wall - hs) * 1000 > self.cfg.max_obs_age_ms:
                    held_hand = True
                    continue
                targets[side] = target
                stamps[side] = hs
                hand_scale = max(hand_scale, math.dist(slice_pts[0][:2], slice_pts[9][:2]))
            if not targets:
                continue
            pid = person.get("id")
            if pid is not None and type(pid) not in (str, int):
                continue
            if locked is not None and pid != locked:
                other_person_seen = True
                continue
            score = person.get("score")
            candidates.append((pid, hand_scale, score if _finite(score) else 0, targets, stamps))
        if not candidates:
            if body_only:
                raise ValueError("pose hands not enabled (expected 59 keypoints)")
            if held_hand:
                raise ValueError("held or stale hand landmarks")
            if missing_hand_stamp:
                raise ValueError("missing hand_image_stamp")
            if other_person_seen and locked is not None:
                raise ValueError("locked operator not visible (bystander ignored; pause/resume to switch)")
            raise ValueError("no visible bound hand (need 21 valid keypoints) or person occluded")
        if len(candidates) > 1 and all(p[0] is None for p in candidates):
            raise ValueError("ambiguous persons without id")
        pid, _, _, targets, stamps = max(candidates, key=lambda p: (
            p[0] is not None and p[0] == self.person_id, p[0] is not None, p[1], p[2]))
        if pid != self.person_id:
            for hand in self.hands.values():
                hand.ema = None
        self.person_id = pid
        if self.state == "running" and self.confirmed_person_id is None and pid is not None:
            self.confirmed_person_id = pid
        return targets, stamps

    def reject(self, reason):
        self.input_error = reason
        self.record_event(reason)
        return False

    def accept(self, payload):
        stamp = payload.get("image_stamp") if isinstance(payload, dict) else None
        if not _finite(stamp) or stamp <= 0:
            return self.reject("missing or invalid image_stamp")
        wall = self._wall_clock()
        age = (wall - stamp) * 1000
        if age < -self.cfg.future_tolerance_ms:
            return self.reject("future image_stamp")
        if age > self.cfg.max_obs_age_ms:
            return self.reject("stale observation")
        if self.stream_stamp is not None and stamp <= self.stream_stamp:
            return self.reject("duplicate or out-of-order observation")
        persons = payload.get("persons")
        if not isinstance(persons, list):
            return self.reject("missing persons")
        now = self._clock()
        if not persons:
            self.stream_stamp, self.input_error = stamp, ""
            self.hand_error = "waiting for person"
            self.ages.append(round(age, 2))
            return False
        try:
            targets, stamps = self.select(persons, stamp, wall)
        except ValueError as exc:
            reason = str(exc)
            if reason.startswith("pose hands not enabled") or reason == "missing hand_image_stamp":
                return self.reject(reason)
            # Valid camera-stamped pose2d frame arrived, but hand is temporarily occluded/edge-on/held:
            # keep stream ready so execute() works before walking into frame and occlusion holds cleanly.
            self.stream_stamp, self.input_error = stamp, ""
            self.hand_error = reason
            if reason == "held or stale hand landmarks":
                self.record_event(reason)
            self.ages.append(round(age, 2))
            return False
        self.stream_stamp = stamp
        self.input_error = self.hand_error = ""
        self.ages.append(round(age, 2))
        if self.state != "running":
            return False
        wrote = False
        cmd_stamp_ms = int(wall * 1000)
        for side, hand in self.hands.items():
            before = hand.commands
            if side in targets:
                try:
                    event = hand.submit(targets[side], cmd_stamp_ms, int(stamps[side] * 1000), now)
                except Exception as exc:
                    self.state = "paused"
                    return self.reject(f"{side} command failed: {exc}")
                if event:
                    self.record_event(f"{side}: {event}")
            else:
                hand.counters["hand_missing"] += 1
            wrote |= hand.commands > before
        return wrote

    @staticmethod
    def _latency_summary(samples):
        if not samples:
            return {"samples": 0, "last": None, "p99": None, "max": None}
        ordered = sorted(samples)
        return {
            "samples": len(ordered),
            "last": samples[-1],
            "p99": ordered[int(len(ordered) * 0.99)],
            "max": ordered[-1],
        }

    def info(self):
        c2c = [v for h in self.hands.values() for v in h.capture_to_command_ms]
        return {
            "state": self.state, "paused": self.state != "running", "armed": self.state == "ready",
            "topic": self.topic, "topic_in": [{"topic": self.topic, "format": "sensor/pose2d"}],
            "input_ready": self.ready(), "input_error": self.input_error,
            "hand_error": self.hand_error,
            "person_id": self.person_id, "confirmed_person_id": self.confirmed_person_id,
            "input_timestamp": self.stream_stamp,
            "feedback_ready": {s: h.measured_baseline() is not None for s, h in self.hands.items()},
            "obs_age_ms": self._latency_summary(self.ages),
            "capture_to_command_ms": self._latency_summary(c2c),
            "commands": sum(h.commands for h in self.hands.values()),
            "last_command_ms": max((h.last_command_ms or 0 for h in self.hands.values()), default=0),
            "last_target": {s: [round(x, 4) for x in h.last] if h.last else None
                            for s, h in self.hands.items()},
            "peak_velocity": {s: [round(v, 3) for v in h.peak_velocity]
                              for s, h in self.hands.items()},
            "counters": {s: dict(h.counters) for s, h in self.hands.items()},
            "control_stream": {s: deepcopy(h.sink.stats()) for s, h in self.hands.items()},
            "rejects": list(self.rejects),
            "reject_counts": dict(self.reject_counts),
        }


class TianyiHandImitatePlugin:
    PREFIX = "hand_imitate"

    def __init__(self, plugin_config, namespace, ros2, hand_arbiter=None, servo_plugin=None,
                 clock=time.monotonic, wall_clock=time.time):
        config = plugin_config or {}
        self._cfg = Settings(**{f.name: config[f.name] for f in fields(Settings) if f.name in config})
        self._default = self._binding(config, ("right", True))
        self._ros = ros2
        self._hand = hand_arbiter
        self._servo = servo_plugin
        self._clock = clock
        self._wall_clock = wall_clock
        self._lock = threading.RLock()
        self._bindings = {}
        self._streams = {}
        self._stop_epoch = 0
        self._stop_epochs = {}
        self._pause_epoch = 0
        self._pause_epochs = {}
        if self._hand is not None:
            self._hand.register_stream_preempt(self.preempt)
        if self._servo is not None:
            self._servo.register_stream_preempt(self.preempt)

    def preempt(self, side, reason):
        affected = tuple(OFFSETS) if side == "both" else (side,)
        paused = 0
        with self._lock:
            for stream in self._streams.values():
                if stream.state == "running" and any(s in affected for s in stream.sides):
                    stream.state = "paused"
                    stream.confirmed_person_id = None
                    for hand in stream.hands.values():
                        hand.ema = None
                        hand.last_sink_ms = None
                        hand.needs_rebase = True
                    stream.record_event(f"preempted by {reason}")
                    paused += 1
        return paused

    @staticmethod
    def _binding(args, default):
        side = args.get("bound_side", default[0])
        mirror = args.get("mirror", default[1])
        if side not in ("left", "right", "both") or type(mirror) is not bool:
            raise ValueError("expected bound_side left/right/both and boolean mirror")
        return side, mirror

    def get_tool(self):
        binding = {
            "bound_side": {"type": "string", "enum": ["left", "right", "both"],
                           "title": "机器人侧", "default": self._default[0]},
            "mirror": {"type": "boolean", "title": "镜像跟随", "default": self._default[1]},
        }
        return {
            "name": self.PREFIX, "type": "actuator", "multiInstance": True,
            "title": "天轶视觉跟手",
            "description": "订阅带采集时间的 pose2d（开启 hands）。启动只订阅，确认后连续跟手，丢手保持姿态。",
            "topic_in": [{"format": "sensor/pose2d", "desc": "body17 + 左右手各21点",
                          "contract": deepcopy(POSE_INPUT_CONTRACT)}],
            "configSchema": {"type": "object", "properties": {
                k: dict(v, scope="instance") for k, v in binding.items()}},
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    # Keep bound_side / mirror exclusively in configSchema (matching
                    # wrist_cameras.py): canvas.js scrapes all inputSchema <select>
                    # elements even when hidden by x-action-params, which would
                    # otherwise inject enum[0] ("left") into execute/resume calls.
                    "action": {"type": "string", "enum": [
                        "config", "start", "execute", "pause", "resume", "stop", "info"]},
                    "instance_id": {"type": "string"}, "input_topic": {"type": "string"},
                    "confirm_motion": {"type": "boolean", "title": "确认运动"},
                },
                "x-action-params": {
                    "execute": {"params": ["confirm_motion"], "description": "确认后开始跟手"},
                    "resume": {"params": ["confirm_motion"], "description": "确认后恢复跟手"},
                    "pause": {"params": [], "description": "立即暂停并保持姿态"},
                    "info": {"params": [], "description": "查看输入、目标和拒绝原因"},
                },
                "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                            "on_interrupt_all": {"action": "pause"}},
                "x-is-dangerous": True,
                "x-resource": list(parse_descriptor(self._cfg.descriptor("both")).resources),
            },
        }

    def start(self):
        pass

    def stop(self):
        self.dispatch("stop", {})

    def _resolve(self, iid):
        if iid:
            return iid
        if len(self._streams) == 1:
            return next(iter(self._streams))
        if len(self._streams) > 1:
            raise ValueError("multiple streams require instance_id")
        return ""

    def _response(self, iid, binding, stream):
        return {
            "instance_id": iid, "bound_side": binding[0], "mirror": binding[1],
            "input_contract": deepcopy(POSE_INPUT_CONTRACT),
            "control_interface": self._cfg.descriptor(binding[0]), "settings": vars(self._cfg).copy(),
            **(stream.info() if stream else {"state": "idle", "input_ready": False}),
        }

    def _open_stream(self, iid, stream):
        try:
            stream.open(
                self._ros,
                lambda msg: self._message(iid, stream, msg),
                lambda: self._tick(iid, stream),
                lambda side, msg: self._hand_state(iid, stream, side, msg),
            )
        except Exception as exc:
            stream.close(self._ros)
            raise ValueError(f"subscribe failed: {exc}") from exc

    def dispatch(self, action, args):
        args = args or {}
        iid = str(args.get("instance_id") or "")
        if action in ("pause", "stop"):
            # 中断钩子可能没有实例 ID，此时必须停止所有输出。
            to_close = []
            with self._lock:
                if action == "stop":
                    if iid:
                        self._stop_epochs[iid] = self._stop_epochs.get(iid, 0) + 1
                    else:
                        self._stop_epoch += 1
                else:
                    if iid:
                        self._pause_epochs[iid] = self._pause_epochs.get(iid, 0) + 1
                    else:
                        self._pause_epoch += 1
                for key, stream in list(self._streams.items()):
                    if iid and iid != key:
                        continue
                    if action == "pause":
                        stream.state = "paused"
                        stream.confirmed_person_id = None
                        for hand in stream.hands.values():
                            hand.ema = None
                            hand.last_sink_ms = None
                            hand.needs_rebase = True
                    else:
                        stream.state = "idle"
                        del self._streams[key]
                        to_close.append((key, stream))
            if action == "pause":
                return {"state": "paused"}
            # Release self._lock before remove_node/destroy_node (matching servo._stop)
            # so any executor callback blocked on self._lock wakes up, sees the stream
            # is gone, and exits without touching a destroyed node.
            errors = []
            for key, stream in to_close:
                try:
                    stream.close(self._ros)
                except Exception as exc:
                    errors.append(f"{key}: {exc}")
            if errors:
                return {"state": "error", "error": ", ".join(errors)}
            return {"state": "idle"}

        try:
            old_stream = None
            new_stream = None
            with self._lock:
                iid = self._resolve(iid)
                stream = self._streams.get(iid)
                binding = self._bindings.get(iid, self._default)
                if action in ("config", "start"):
                    binding = self._binding(args, binding)
                    if stream and binding != (stream.side, stream.mirror):
                        if stream.state == "running":
                            raise ValueError("stop before rebinding")
                        # Ready/paused stream can rebind safely by recreating
                        # its domain-0 publishers/subscriptions while staying disarmed.
                        new_sides = set(OFFSETS) if binding[0] == "both" else {binding[0]}
                        if any(new_sides.intersection(s.sides)
                               for k, s in self._streams.items() if k != iid):
                            raise ValueError("hand already bound to a live stream")
                        topic = stream.topic
                        stream.state = "idle"
                        old_stream = self._streams.pop(iid)
                        new_stream = _Stream(topic, *binding, self._cfg, self._clock, self._wall_clock)
                    elif action == "config":
                        self._bindings[iid] = binding
                        return {"state": "configured", "instance_id": iid,
                                "bound_side": binding[0], "mirror": binding[1]}
                    elif stream:
                        if stream.state == "running":
                            raise ValueError("already running")
                        return self._response(iid, binding, stream)
                    else:
                        topic = args.get("input_topic")
                        if not topic:
                            topics = args.get("input_topics")
                            if topics is not None:
                                if not isinstance(topics, list):
                                    raise ValueError("invalid input_topics")
                                topic = topics[0] if topics else ""
                        if not isinstance(topic, str) or not topic.strip():
                            raise ValueError("input_topic is required; wire a sensor/pose2d source")
                        candidate = _Stream(topic.strip(), *binding, self._cfg, self._clock, self._wall_clock)
                        if any(set(candidate.sides).intersection(s.sides) for s in self._streams.values()):
                            raise ValueError("hand already bound to a live stream")
                        new_stream = candidate
                elif action in ("execute", "resume"):
                    if not stream:
                        raise ValueError("start first")
                    if (
                        (args.get("bound_side") is not None and args.get("bound_side") != stream.side)
                        or (args.get("mirror") is not None and args.get("mirror") != stream.mirror)
                    ):
                        raise ValueError("stop before rebinding")
                    if args.get("confirm_motion") is not True:
                        raise ValueError("confirm_motion: true required")
                    if not stream.ready():
                        raise ValueError(stream.input_error or "stale observation")
                    if self._hand is not None and self._hand.motion_in_flight(stream.side):
                        raise ValueError("hand motion in flight")
                    if self._servo is not None and self._servo.is_streaming():
                        raise ValueError("servo stream is active")
                    now_mono = self._clock()
                    baselines = {}
                    for side, hand in stream.hands.items():
                        measured = hand.measured_baseline(now_mono)
                        if measured is None:
                            raise ValueError(f"missing or stale {side} hand feedback")
                        baselines[side] = measured
                    for side, hand in stream.hands.items():
                        hand.rebase(baselines[side])
                    # Bind this confirmation to the currently visible operator (or
                    # to the first operator who appears if confirming before walking in).
                    stream.confirmed_person_id = stream.person_id if not stream.hand_error else None
                    stream.state = "running"
                    return self._response(iid, binding, stream)
                elif action == "info":
                    return self._response(iid, binding, stream)
                else:
                    raise ValueError(f"unknown action: {action}")
                stop_snap = (self._stop_epoch, self._stop_epochs.get(iid, 0))
                pause_snap = (self._pause_epoch, self._pause_epochs.get(iid, 0))

            # Perform ROS node teardown/creation outside self._lock.
            if old_stream is not None:
                old_stream.close(self._ros)
            self._open_stream(iid, new_stream)
            conflict = None
            with self._lock:
                if (self._stop_epoch, self._stop_epochs.get(iid, 0)) != stop_snap:
                    conflict = "stopped during start"
                elif iid in self._streams or any(
                    set(new_stream.sides).intersection(s.sides) for s in self._streams.values()
                ):
                    conflict = "hand already bound to a live stream"
                else:
                    if (self._pause_epoch, self._pause_epochs.get(iid, 0)) != pause_snap:
                        new_stream.state = "paused"
                    self._streams[iid] = new_stream
                    self._bindings[iid] = binding
                    if action == "config":
                        return {"state": "configured", "instance_id": iid,
                                "bound_side": binding[0], "mirror": binding[1]}
                    return self._response(iid, binding, new_stream)
            new_stream.close(self._ros)
            raise ValueError(conflict)
        except ValueError as exc:
            return {"state": "error", "error": str(exc)}

    def accept(self, payload, instance_id=None):
        with self._lock:
            try:
                stream = self._streams.get(self._resolve(instance_id))
            except ValueError:
                return False
            return stream.accept(payload) if stream else False

    def _message(self, iid, stream, msg):
        with self._lock:
            if self._streams.get(iid) is not stream:
                return
            try:
                payload = json.loads(msg.data)
            except (ValueError, TypeError, RecursionError):
                stream.reject("invalid JSON")
                return
            stream.accept(payload)

    def _hand_state(self, iid, stream, side, msg):
        with self._lock:
            if self._streams.get(iid) is not stream:
                return
            hand = stream.hands.get(side)
            if hand is not None:
                hand.observe_state(msg)

    def _tick(self, iid, stream):
        with self._lock:
            if self._streams.get(iid) is stream and stream.state == "running":
                for side, hand in stream.hands.items():
                    outcome = hand.sink.tick()
                    if outcome:
                        stream.record_event(f"{side}: {outcome.reason}")

"""Continuous visual servo card for the LinkerHand L20 (USB-CAN).

This card is the non-Lite counterpart of ``l20_lite/visual_follow.py``. It is
deliberately a driver card: the calibration and the raw protocol values are
specific to the L20 and must never be invented by a generic perception card.

Input is the ``sensor/pose2d`` stream published by the Perception ``pose``
card. The pose card is not modified: ``servo`` parses its ``persons[]``
payload, takes the appended 21-point hand block from the 59-point skeleton
(17 body + left hand + right hand), converts it to five 0..1 finger curls,
and maps those curls onto the L20's own calibrated 20-element pose vectors.
Unlike the lean ``data/json`` topic, the skeleton topic always carries full
hand keypoints when the pose card's ``hands`` channel is on.

Why this lives in the driver layer:

* ``pose`` reports body-relative handedness; which physical L20 to move is a
  driver-side binding decision.
* The 20-vector layout (five pitches, five yaw, thumb roll, five tips) and
  the 0..255 safety limits belong to this hand.
* Energizing, speed/current writes, watchdog release and motion ownership are
  the same responsibilities as the other L20 actuator cards.

Safety gates mirror the Lite card:

* ``start`` subscribes and stays disarmed. Only ``resume`` with a boolean
  ``confirm_motion: true`` energizes the hand.
* The bound side must be detected on the CAN bus. With no binding, exactly one
  hand may be auto-selected.
* A motion on the same physical hand (``hand``, ``hand_gesture``,
  ``hand_grasp``) reserves the controller; ``servo`` refuses to run instead of
  fighting it.
* One person (and one hand of that person) must be unambiguous. With more,
  configure ``person_id``; otherwise the sample is rejected.
* No fresh sample for ``watchdog_ms`` releases torque and pauses the stream.
  Fresh pose data does **not** re-energize: an explicit ``resume`` with
  ``confirm_motion: true`` is required after an operator has approached the hand.
* Every command is clamped to ``max_step`` raw units per joint.

Opposing the thumb is limited to pitch and tip by default. L20's yaw and
thumb-roll motors are held at their calibrated open-pose values unless
explicitly enabled, because the vision model does not measure those DOFs.
"""

from __future__ import annotations

import json
import math
import re
import threading
import time

from common.control import ControlSink, SCHEMA, parse_descriptor
from common.vendor_runtime import action_schema, tool
from can_client import validate_position_vector
from hand_device import (
    GLOBAL_BUS_LOCK,
    claim_motion,
    release_motion,
    verify_hand_connection,
)

PREFIX = "servo"

# L20 20-vector layout (see can_client.vector20_to_named16).
BASE = (0, 1, 2, 3, 4)      # thumb, index, middle, ring, pinky pitch
YAW = (5, 6, 7, 8, 9)       # thumb, index, middle, ring, pinky yaw
THUMB_ROLL = 10
TIP = (15, 16, 17, 18, 19)  # thumb, index, middle, ring, pinky tip
FINGER_NAMES = ("thumb", "index", "middle", "ring", "pinky")

# Same 21-point order as Perception's hand_runtime and hand_landmarks.
_FINGERS = {
    "thumb": (1, 2, 3, 4),
    "index": (5, 6, 7, 8),
    "middle": (9, 10, 11, 12),
    "ring": (13, 14, 15, 16),
    "pinky": (17, 18, 19, 20),
}
_LM_THUMB_TIP = 4
_LM_FINGER_TIPS = (8, 12, 16, 20)
_LM_PALM = (0, 5, 9, 13, 17)

SPEED_RATIOS = (1.0, 1.5, 2.0, 2.5, 3.0)


# ── geometry: 21 landmarks -> five 0..1 curls ───────────────────────────────

def _bend(a, b, c) -> float:
    ux, uy = a[0] - b[0], a[1] - b[1]
    vx, vy = c[0] - b[0], c[1] - b[1]
    norm = math.hypot(ux, uy) * math.hypot(vx, vy)
    if norm < 1e-8:
        raise ValueError("degenerate hand keypoints")
    cosine = max(-1.0, min(1.0, (ux * vx + uy * vy) / norm))
    return (math.pi - math.acos(cosine)) / math.pi


def _extension_curl(points, a, b, d, *, open_ratio, fist_ratio) -> float:
    proximal = math.hypot(points[b][0] - points[a][0],
                          points[b][1] - points[a][1])
    full = math.hypot(points[d][0] - points[a][0],
                      points[d][1] - points[a][1])
    if proximal < 1e-6:
        raise ValueError("degenerate hand keypoints")
    ratio = full / proximal
    return max(0.0, min(1.0,
                        (open_ratio - ratio) / max(open_ratio - fist_ratio, 1e-6)))


def _thumb_opposition_curl(points, *, open_reach=2.2, fist_reach=1.0) -> float:
    scale = math.hypot(points[9][0] - points[0][0],
                       points[9][1] - points[0][1])
    if scale < 1e-6:
        raise ValueError("degenerate hand keypoints")
    reach = math.hypot(points[4][0] - points[17][0],
                       points[4][1] - points[17][1]) / scale
    return max(0.0, min(1.0,
                        (open_reach - reach) / max(open_reach - fist_reach, 1e-6)))


def flexions_from_landmarks(landmarks, *, open_ratio=2.2, fist_ratio=0.5,
                            thumb_open_ratio=1.8, thumb_fist_ratio=0.75) -> dict:
    """Compute five 0..1 curls from 21 keypoints, with no numpy dependency.

    This is a math-only port of Perception's ``hand_landmarks.retarget.flexions``
    so the driver image does not need a new Python package. The third value is
    treated as confidence/visibility and is ignored by the geometry.
    """
    if not isinstance(landmarks, (list, tuple)) or len(landmarks) != 21:
        raise ValueError("expected 21 hand landmarks")
    points = []
    for point in landmarks:
        if not isinstance(point, (list, tuple)) or len(point) < 2:
            raise ValueError("hand landmark must contain x and y")
        points.append((float(point[0]), float(point[1])))

    result = {}
    for name, (a, b, c, d) in _FINGERS.items():
        angle_curl = 0.8 * _bend(points[a], points[b], points[c]) + \
                     0.2 * _bend(points[b], points[c], points[d])
        if name == "thumb":
            opp = _thumb_opposition_curl(points)
            ext = _extension_curl(points, a, b, d,
                                  open_ratio=thumb_open_ratio,
                                  fist_ratio=thumb_fist_ratio)
            result[name] = max(0.0, min(1.0, 0.7 * opp + 0.3 * ext))
        else:
            ext = _extension_curl(points, a, b, d,
                                  open_ratio=open_ratio, fist_ratio=fist_ratio)
            result[name] = max(0.0, min(1.0, 0.6 * angle_curl + 0.4 * ext))
    return result


def thumb_opposition_from_landmarks(landmarks, *, palm_open=2.0, palm_fist=0.6,
                                    mouth_open=0.8, mouth_fist=0.1,
                                    pinch_ratio=1.3, pinch_fist=0.3) -> float:
    """Graded thumb opposition from palm geometry and nearest fingertip."""
    try:
        if len(landmarks) != 21:
            raise ValueError("landmarks must have 21 points")
        p = [(float(v[0]), float(v[1])) for v in landmarks]
        scale = math.hypot(p[9][0] - p[0][0], p[9][1] - p[0][1])
        if scale < 1e-6:
            raise ValueError("degenerate palm scale")
        cx = sum(p[i][0] for i in _LM_PALM) / len(_LM_PALM)
        cy = sum(p[i][1] for i in _LM_PALM) / len(_LM_PALM)
        tip = p[_LM_THUMB_TIP]
        to_palm = math.hypot(tip[0] - cx, tip[1] - cy) / scale
        ax, ay = p[5]
        bx, by = p[17]
        vx, vy = bx - ax, by - ay
        vv = vx * vx + vy * vy
        if vv < 1e-12:
            raise ValueError("degenerate palm mouth")
        mouth = abs(vx * (tip[1] - ay) - vy * (tip[0] - ax)) / math.sqrt(vv) / scale
        nearest = min(math.hypot(tip[0] - p[i][0], tip[1] - p[i][1])
                      for i in _LM_FINGER_TIPS) / scale
    except (ValueError, TypeError, IndexError, KeyError, ZeroDivisionError):
        return 0.0

    def norm(value, open_v, fist_v):
        return max(0.0, min(1.0,
                            (open_v - value) / max(open_v - fist_v, 1e-6)))

    return float(max(0.6 * norm(to_palm, palm_open, palm_fist) +
                     0.4 * norm(mouth, mouth_open, mouth_fist),
                     norm(nearest, pinch_ratio, pinch_fist)))


def adaptive_weight(value, lo, hi, min_span=0.02):
    """Map an observed weight onto 0..1 using the running min/max range."""
    w = max(0.0, min(1.0, float(value)))
    lo = w if lo is None else min(float(lo), w)
    hi = w if hi is None else max(float(hi), w)
    if hi - lo < min_span:
        return 0.0, lo, hi
    return (w - lo) / (hi - lo), lo, hi


def normalized_grasp(flexions: dict, fist_reference: float) -> dict:
    """Map a verified human full fist onto the robot's fist endpoint."""
    if not 0.05 <= fist_reference <= 1.0:
        raise ValueError("fist_reference must be in 0.05..1.0")
    out = {}
    for name in FINGER_NAMES:
        value = flexions.get(name)
        if isinstance(value, bool):
            raise ValueError(f"flexions.{name} must be a number in 0..1")
        try:
            value = float(value)
        except (TypeError, ValueError):
            raise ValueError(f"flexions.{name} must be a number in 0..1") from None
        if not 0.0 <= value <= 1.0:
            raise ValueError(f"flexions.{name} must be in 0..1, got {value}")
        out[name] = min(1.0, value / fist_reference)
    return out


def clamp_step(current, target, max_step):
    """Limit one command to max_step raw units on every joint."""
    return [c + max(-max_step, min(max_step, t - c))
            for c, t in zip(current, target)]


THUMB_MOTORS = (0, 5, 10, 15)
ACTIVE_MOTORS = tuple(range(11)) + tuple(range(15, 20))


def staged_step(current, target, max_step, *, thumb_last=True,
                tolerance=18, stage=True):
    """Step fingers first, thumb last, as the hand_gesture card does.

    Moving the thumb simultaneously with a closing finger is what made the
    pinch collide. Holding the thumb until the other fingers have mostly
    arrived lets it adduct onto a settled finger instead of sweeping through it.
    `stage` is time-limited by the caller so a slow finger cannot block the
    thumb forever.
    """
    if not thumb_last or not stage:
        return clamp_step(current, target, max_step)
    others = [i for i in ACTIVE_MOTORS if i not in THUMB_MOTORS]
    pending = any(abs(target[i] - current[i]) > tolerance for i in others)
    thumb_moving = max(abs(target[i] - current[i]) for i in THUMB_MOTORS) > 8
    if pending and thumb_moving:
        out = list(current)
        for i in others:
            out[i] = current[i] + max(-max_step, min(max_step, target[i] - current[i]))
        return out
    return clamp_step(current, target, max_step)


def target_from_flexions(flexions, open_pose, fist_pose, *, gamma=1.0,
                         gear_flexions=None, thumb_override=None,
                         thumb_motion_limit=1.0, drive_tips=True,
                         drive_yaw=False, thumb_yaw_enabled=False):
    """Map five curls onto an L20 20-element position vector.

    The five finger base pitches and (optionally) the five fingertip joints
    follow their own finger's curl. Yaw and thumb roll are not measured by the
    vision model and stay at the calibrated open pose unless explicitly
    enabled for thumb yaw.
    """
    if not isinstance(flexions, dict):
        raise ValueError("flexions must be an object")
    if isinstance(thumb_motion_limit, bool) or \
            not 0.0 <= float(thumb_motion_limit) <= 1.0:
        raise ValueError("thumb_motion_limit must be in 0..1")
    gear = gear_flexions if gear_flexions is not None else flexions
    target = list(open_pose)

    if thumb_override is not None:
        raw_thumb = float(thumb_override)
    else:
        raw_thumb = float(gear.get("thumb", 0.0))
    if not 0.0 <= raw_thumb <= 1.0:
        raise ValueError("thumb curl must be in 0..1")
    thumb_weight = min(raw_thumb ** gamma, float(thumb_motion_limit))

    for name, base, tip, yaw in zip(FINGER_NAMES, BASE, TIP, YAW):
        value = gear.get(name) if name == "thumb" else flexions.get(name)
        if value is None:
            raise ValueError(f"flexions missing {name}")
        if isinstance(value, bool):
            raise ValueError(f"flexions.{name} must be a number in 0..1")
        curl = float(value)
        if not 0.0 <= curl <= 1.0:
            raise ValueError(f"flexions.{name} must be in 0..1, got {curl}")
        weight = thumb_weight if name == "thumb" else curl ** gamma
        target[base] = max(0, min(255,
                                  round(open_pose[base] +
                                        weight * (fist_pose[base] - open_pose[base]))))
        if drive_tips:
            target[tip] = max(0, min(255,
                                     round(open_pose[tip] +
                                           weight * (fist_pose[tip] - open_pose[tip]))))
        if drive_yaw and name != "thumb":
            target[yaw] = max(0, min(255,
                                     round(open_pose[yaw] +
                                           weight * (fist_pose[yaw] - open_pose[yaw]))))
    if thumb_yaw_enabled:
        target[YAW[0]] = max(0, min(255, round(
            open_pose[YAW[0]] +
            thumb_weight * (fist_pose[YAW[0]] - open_pose[YAW[0]]))))
    target[THUMB_ROLL] = open_pose[THUMB_ROLL]
    return target


def build_descriptor(config: dict) -> dict:
    """Declare the 20-value raw L20 position space to the shared sink."""
    max_step = int(config.get("max_step", 10))
    max_hz = float(config.get("max_hz", 25))
    return {
        "control_interface": SCHEMA,
        "mode": "joint_position",
        "dof": 20,
        "joint_names": [f"l20_{i:02d}" for i in range(20)],
        "units": {"position": "raw_u8", "time": "s"},
        "limits": {
            # 11..14 are protocol-reserved and never serialized. Pin them so a
            # producer cannot receive an applied verdict for an unactuated axis.
            "lower": [0.0] * 20,
            "upper": [0.0 if i in range(11, 15) else 255.0 for i in range(20)],
            "max_delta_per_step": [1.0 if i in range(11, 15) else float(max_step)
                                   for i in range(20)],
        },
        "frame": "hand_base_link",
        "rate": {
            "max_hz": max_hz,
            "expected_hz": max_hz,
            "watchdog_ms": int(config.get("watchdog_ms", 1000)),
            "max_obs_age_ms": int(config.get("max_obs_age_ms", 500)),
        },
        "force_torque": None,
        "urdf_ref": "model",
    }


# ── plugin ───────────────────────────────────────────────────────────────────

class ServoPlugin:
    PREFIX = PREFIX

    def __init__(self, hand, config, global_config=None, ros2=None):
        self.hand = hand
        self.config = dict(config)
        self.global_config = dict(global_config or {})
        self._ros2 = ros2
        self._lock = threading.RLock()
        self._bindings: dict = {}
        self._default_binding: dict = {}
        self._controllers: dict = {}
        self._streams: dict = {}
        self._nodes: dict = {}
        self._topics: dict = {}
        self._last_error = ""
        self._rejects: list = []

        self.speed = self._setting(self.config.get("speed", 85), "speed")
        self.speed_ratio = float(self.config.get("speed_ratio", 1.0))
        if self.speed_ratio not in SPEED_RATIOS:
            raise ValueError("speed_ratio must be 1.0/1.5/2.0/2.5/3.0")
        self.torque = self._setting(self.config.get("torque", 120), "torque")
        self.max_hz = float(self.config.get("max_hz", 10))
        if not 0 < self.max_hz <= 30:
            raise ValueError("servo.max_hz must be in (0, 30]")
        self.max_step = int(self.config.get("max_step", 32))
        if not 1 <= self.max_step <= 255:
            raise ValueError("servo.max_step must be in 1..255")
        self.control_hz = float(self.config.get("control_hz", 15))
        if not 1.0 <= self.control_hz <= 30.0:
            raise ValueError("servo.control_hz must be in 1..30")
        self.thumb_last_step = bool(self.config.get("thumb_last_step", True))
        self.stage_window_s = float(self.config.get("stage_window_s", 1.2))
        if not 0.2 <= self.stage_window_s <= 5.0:
            raise ValueError("servo.stage_window_s must be in 0.2..5")
        self.watchdog_ms = int(self.config.get("watchdog_ms", 600))
        if not 100 <= self.watchdog_ms <= 5000:
            raise ValueError("servo.watchdog_ms must be in 100..5000")
        self.max_obs_age_ms = int(self.config.get("max_obs_age_ms", 500))
        if not 50 <= self.max_obs_age_ms <= 5000:
            raise ValueError("servo.max_obs_age_ms must be in 50..5000")

        self.fist_reference = float(self.config.get("fist_reference", 0.6))
        self.flexion_gain = float(self.config.get("flexion_gain", 1.0))
        self.flexion_gamma = float(self.config.get("flexion_gamma", 1.0))
        if not 1.0 <= self.flexion_gain <= 10.0:
            raise ValueError("servo.flexion_gain must be in 1..10")
        if not 0.05 <= self.flexion_gamma <= 2.0:
            raise ValueError("servo.flexion_gamma must be in 0.05..2.0")
        self.angle_deadband_deg = float(self.config.get("angle_deadband_deg", 4))
        if not 0.0 <= self.angle_deadband_deg <= 45.0:
            raise ValueError("servo.angle_deadband_deg must be in 0..45")
        self.deadband = self.angle_deadband_deg / 180.0

        self.thumb_from_landmarks = bool(self.config.get("thumb_from_landmarks", True))
        self.thumb_adaptive = bool(self.config.get("thumb_adaptive", True))
        self.thumb_flexion_gain = float(self.config.get("thumb_flexion_gain", 1.8))
        self.thumb_gain = float(self.config.get("thumb_gain", 1.8))
        self.thumb_bias = float(self.config.get("thumb_bias", 0.0))
        if not 1.0 <= self.thumb_flexion_gain <= 10.0:
            raise ValueError("servo.thumb_flexion_gain must be in 1..10")
        if not 1.0 <= self.thumb_gain <= 10.0 or not -1.0 <= self.thumb_bias <= 1.0:
            raise ValueError("servo.thumb_gain must be 1..10 and thumb_bias -1..1")
        self.thumb_motion_limit = float(self.config.get("thumb_motion_limit", 0.65))
        if not 0.0 < self.thumb_motion_limit <= 1.0:
            raise ValueError("servo.thumb_motion_limit must be in (0, 1]")
        self.drive_tips = bool(self.config.get("drive_tips", True))
        self.drive_yaw = bool(self.config.get("drive_yaw", False))
        # The pose model can label a single hand as the wrong side when the
        # back faces the camera. With exactly one hand in frame the anatomy is
        # still unambiguous, so use it rather than refusing to follow.
        self.handedness_fallback = bool(self.config.get("handedness_fallback", False))
        # A single missed CAN feedback frame must not end a running session.
        self.max_can_timeouts = int(self.config.get("max_can_timeouts", 8))
        self.thumb_yaw_enabled = bool(self.config.get("thumb_yaw_enabled", False))
        self.require_handedness = bool(self.config.get("require_handedness", True))
        self.person_id = self.config.get("person_id")
        self.min_hand_visibility = float(self.config.get("min_hand_visibility", 0.3))
        if not 0.0 <= self.min_hand_visibility <= 1.0:
            raise ValueError("servo.min_hand_visibility must be in 0..1")

        self._calibration: dict = {}
        for side in ("left", "right"):
            open_pose = self.config.get(f"{side}_open_pose")
            fist_pose = self.config.get(f"{side}_fist_pose")
            if open_pose is None and fist_pose is None:
                continue
            if open_pose is None or fist_pose is None:
                raise ValueError(f"{side} servo needs both open and fist poses")
            self._calibration[side] = (
                validate_position_vector(open_pose, f"{side}_open_pose"),
                validate_position_vector(fist_pose, f"{side}_fist_pose"),
            )
        if not self._calibration:
            raise ValueError("servo needs left/right open_pose and fist_pose")
        self._descriptor_raw = build_descriptor(self.config)
        self._descriptor = parse_descriptor(self._descriptor_raw)
        self._retargeter = None
        self._trajectory = None
        mapping_mode = self.config.get("mapping_mode", "legacy")
        if mapping_mode not in ("legacy", "calibrated", "kinematic"):
            raise ValueError("servo.mapping_mode must be legacy/calibrated/kinematic")
        if mapping_mode in ("calibrated", "kinematic"):
            if not bool(self.config.get("calibration_verified", False)):
                raise ValueError(
                    "servo.mapping_mode requires calibration_verified=true after "
                    "the G20/L25NS assets are replaced with verified L20-10 data")
            mapping_config = dict(self.global_config)
            plugins = dict(mapping_config.get("plugins") or {})
            plugins["servo"] = self.config
            mapping_config["plugins"] = plugins
            if mapping_mode == "kinematic":
                if not bool(self.config.get("right_urdf_verified", False)):
                    raise ValueError(
                        "servo.mapping_mode=kinematic requires right_urdf_verified=true "
                        "after replacing the L25NS right URDF with a traceable L20-10 model")
                from servo_retarget import ServoRetargeter, AngleTrajectory
                self._retargeter = ServoRetargeter(mapping_config)
                self._trajectory = AngleTrajectory(self._retargeter, self.config)
            else:
                from retarget import Retargeter
                self._retargeter = Retargeter(mapping_config)

    @staticmethod
    def _setting(value, name):
        if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= 255:
            raise ValueError(f"{name} must be an integer in 1..255")
        return value

    def get_tool(self):
        schema = action_schema(
            {
                "start": (["input_topic"],
                          "订阅 pose 的 sensor/pose2d 骨架并待命（不通电、不驱动）"),
                "stop": ([], "停止跟随并立即卸力"),
                "pause": ([], "暂停跟随并卸力；保留绑定"),
                "resume": (["confirm_motion"], "确认安全后开始跟随"),
                "info": ([], "只读查看绑定、目标与拒绝原因"),
                "config": (["bound_side"], "绑定左手或右手；保存配置不会运动"),
            },
            {
                "confirm_motion": {
                    "type": "boolean", "const": True,
                    "description": "确认手及周围安全后填入 true；只有 resume 需要",
                },
                "input_topic": {
                    "type": "string",
                    "description": "pose 卡的 sensor/pose2d 骨架输出",
                },
                "bound_side": {"type": "string", "enum": ["left", "right"]},
                "person_id": {
                    "type": ["integer", "string"],
                    "description": "多人画面时指定 pose track id；不填则要求画面中只有一只目标手",
                },
                "instance_id": {"type": "string"},
            },
        )
        schema["allOf"] = [{
            "if": {"properties": {"action": {"enum": ["resume"]}}},
            "then": {"required": ["confirm_motion"]},
        }]
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop"},
                             "on_interrupt_all": {"action": "stop"}}
        schema["x-workbench"] = {"entry": "resume"}
        definition = tool(
            PREFIX, "actuator",
            "L20 视觉伺服：消费 pose 卡的 sensor/pose2d 手部关键点，按已标定姿态驱动 20 维原始关节位置。",
            schema,
            topic_in=[{"format": "sensor/pose2d",
                       "desc": "pose 卡 sensor/pose2d 骨架（需开启 hands 通道）"}],
        )
        definition["title"] = "L20 视觉伺服"
        definition["multiInstance"] = True
        definition["configSchema"] = {
            "type": "object",
            "properties": {
                "bound_side": {"type": "string", "enum": ["left", "right"],
                               "scope": "instance",
                               "title": "绑定灵巧手"},
                "person_id": {"type": ["integer", "string"],
                              "scope": "instance",
                               "title": "画面中的人（pose track id）"},
            },
        }
        return definition

    def start(self):
        """Bundle lifecycle. A container restart must never energize the hand."""

    def stop(self):
        self._stop_streams()

    # ── lifecycle helpers ────────────────────────────────────────────────────

    def _binding_for(self, instance_id: str) -> dict:
        """Find this card's binding even if config/start used different keys.

        The canvas may save gear config without an instance_id and supply one
        on project start. With exactly one configured card that is
        unambiguous, so reuse the only binding instead of asking for an ID the
        operator cannot see.
        """
        binding = self._bindings.get(instance_id)
        if binding is not None:
            return dict(binding)
        with self._lock:
            if len(self._bindings) == 1:
                return dict(next(iter(self._bindings.values())))
        return dict(self._default_binding)

    def _side_for(self, instance_id: str):
        binding = self._binding_for(instance_id)
        side = binding.get("side")
        found = self.hand._discover()
        if side is None:
            if not found:
                raise RuntimeError(
                    "CAN 上检测到 0 只手；检查 L20 电源、can0 接口、CAN ID "
                    "以及容器是否挂载 /dev")
            if len(found) > 1:
                raise RuntimeError("检测到两只手；请在 servo 实例配置里选择 bound_side")
            side = next(iter(found))
        if side not in found:
            raise RuntimeError(f"绑定的 {side} 手未连接")
        if side not in self._calibration:
            raise RuntimeError(f"{side} 手没有视觉伺服所需的 open/fist 标定")
        return side, found[side]

    def _controller(self, instance_id: str, side: str, channel: str):
        with self._lock:
            ctrl = self.hand.get_controller_for_side(side, channel)
            self._controllers[instance_id] = ctrl
            return ctrl

    def _release(self, instance_id: str):
        ctrl = self._controllers.get(instance_id)
        if ctrl is None:
            return
        with self.hand._bus_lock:
            try:
                ctrl.get().set_currents([0, 0, 0, 0, 0])
            except Exception:  # noqa: BLE001 -- unplug must not block stop
                pass

    def _energize(self, instance_id: str):
        ctrl = self._controllers.get(instance_id)
        if ctrl is None:
            return
        speed = min(255, max(1, round(self.speed * self.speed_ratio)))
        with self.hand._bus_lock:
            ctrl.get().set_speeds([speed] * 5)
            ctrl.get().set_currents([self.torque] * 5)

    def _sink_watchdog(self, instance_id: str) -> None:
        self._release(instance_id)
        with self._lock:
            stream = self._streams.get(instance_id)
            if stream is not None:
                stream["starved"] = True
                # Do not auto-resume. An operator who approaches the hand
                # after the watchdog must confirm resume explicitly.
                stream["paused"] = True
                self._last_error = (
                    f"pose 数据超过 {self.watchdog_ms} ms 未更新，"
                    "已释放力矩；需重新 confirm_motion 恢复")
        self._reject("watchdog")

    def _apply_values(self, instance_id: str, values) -> None:
        with self._lock:
            stream = self._streams.get(instance_id)
        if stream is None:
            return
        if stream.get("paused") or stream.get("starved"):
            return
        with self.hand._bus_lock:
            ctrl = self._controllers.get(instance_id)
            if ctrl is None:
                raise RuntimeError("controller missing")
            client = ctrl.get()
            current = client.get_positions_vector()
            if len(current) != 20:
                raise RuntimeError(f"device returned {len(current)} positions")
            target = [int(max(0, min(255, round(float(v))))) for v in values]
            command = self._staged_command(stream, current, target, time.monotonic())
            client.set_joint_positions(command)
            if "pending_trajectory" in stream:
                stream["trajectory"] = stream.pop("pending_trajectory")
        stream["can_timeouts"] = 0

    def _submit(self, instance_id: str, stream: dict, target, obs_ms: int,
                stamp_ms: int | None = None) -> bool:
        sink = stream.get("sink")
        if sink is None:
            return False
        seq = stream.get("seq", 0) + 1
        # Advance before admission: the sink records a sequence during
        # arbitration, even when the subsequent apply raises and retries.
        stream["seq"] = seq
        now_ms = int(time.time() * 1000)
        message = {
            "schema": SCHEMA, "mode": "joint_position", "dof": 20,
            "seq": seq, "stamp_ms": now_ms if stamp_ms is None else int(stamp_ms),
            "obs_stamp_ms": int(obs_ms), "ttl_ms": self.max_obs_age_ms,
            "source": f"servo:{instance_id}",
            "values": [float(v) for v in target],
        }
        # Reserved slots are zero in the 20-vector and cannot be commanded.
        message["values"][11:15] = [0.0] * 4
        outcome = sink.submit(message)
        if outcome.applied:
            return True
        self._reject(f"{outcome.verdict.value}: {outcome.reason}")
        return False

    def _stop_stream(self, instance_id: str) -> bool:
        with self._lock:
            stream = self._streams.pop(instance_id, None)
        if stream is None:
            return False
        with stream.setdefault("command_lock", threading.RLock()):
            self._release(instance_id)
            stream_owner = (id(self), instance_id)
            ctrl = self._controllers.get(instance_id)
            if ctrl is not None:
                release_motion(ctrl, stream_owner)
        self._close_node(instance_id)
        return True

    def _stop_streams(self):
        with self._lock:
            streams = list(self._streams)
        for instance_id in streams:
            self._stop_stream(instance_id)
        self._close_node()

    def _close_node(self, instance_id: str | None = None):
        if instance_id is None:
            with self._lock:
                nodes = list(self._nodes.values())
                self._nodes.clear()
                self._topics.clear()
        else:
            with self._lock:
                node = self._nodes.pop(instance_id, None)
                self._topics.pop(instance_id, None)
                nodes = [] if node is None else [node]
        for node in nodes:
            try:
                if self._ros2 is not None and self._ros2.executor_core is not None:
                    self._ros2.executor_core.remove_node(node)
            finally:
                node.destroy_node()

    def _resolve_instance(self, instance_id: str) -> str:
        if instance_id and instance_id in self._streams:
            return instance_id
        with self._lock:
            if not self._streams:
                return instance_id
            if len(self._streams) == 1:
                return next(iter(self._streams))
        return instance_id

    def _write_instance(self, instance_id: str) -> str:
        """Resolve a stable key for config/start when the canvas omits it.

        A single servo card should never have to type an opaque ``instance_id``.
        If some caller already configured exactly one card, reuse that key;
        otherwise use a fixed default. With multiple cards we refuse to guess
        which hand to bind.
        """
        if instance_id:
            return instance_id
        with self._lock:
            keys = set(self._streams) | set(self._bindings)
            if len(keys) == 1:
                return next(iter(keys))
            if len(keys) > 1:
                raise ValueError("多张 servo 卡时必须传 instance_id，不能自动猜测")
        return "_default"

    # ── dispatch ─────────────────────────────────────────────────────────────

    def dispatch(self, action: str, args: dict):
        args = dict(args or {})
        raw_id = str(args.get("instance_id") or "")
        if action == "config" and not raw_id:
            # Older saved shared rows are replayed without a card identity,
            # even after the schema becomes instance-scoped. Store defaults
            # separately; never guess a card or overwrite an active binding.
            side = args.get("bound_side")
            if side not in ("left", "right"):
                raise ValueError("请在卡片齿轮里选择 bound_side (left/right)")
            person_id = args.get("person_id")
            if person_id in ("", None):
                person_id = None
            with self._lock:
                self._default_binding = {"side": side, "person_id": person_id}
            return {"state": "configured", "instance_id": "_default",
                    "scope": "default", "bound_side": side, "person_id": person_id}
        if action in ("config", "start"):
            try:
                instance_id = self._write_instance(raw_id)
            except ValueError as error:
                if action == "start":
                    return {"state": "error", "error": str(error)}
                raise
        else:
            instance_id = self._resolve_instance(raw_id)

        if action == "config":
            side = args.get("bound_side")
            if side not in ("left", "right"):
                raise ValueError("请在卡片齿轮里选择 bound_side (left/right)")
            person_id = args.get("person_id")
            if person_id in ("", None):
                person_id = None
            with self._lock:
                if instance_id in self._streams:
                    # Canvas replays saved configuration before actions. An
                    # identical replay must not prevent resume/start.
                    current = self._binding_for(instance_id)
                    current_person = current.get("person_id")
                    same_person = (current_person is None and person_id is None) or (
                        current_person is not None and person_id is not None
                        and str(current_person) == str(person_id))
                    if current.get("side") != side or not same_person:
                        raise RuntimeError("请先停止 servo，再修改左右手或 person_id 绑定")
                self._bindings[instance_id] = {"side": side, "person_id": person_id}
            return {"state": "configured", "instance_id": instance_id,
                    "bound_side": side, "person_id": person_id}

        if action == "info":
            found = self.hand._discover()
            with self._lock:
                stream = dict(self._streams.get(instance_id) or {})
                binding = self._binding_for(instance_id)
            return {
                "state": ("armed" if stream.get("paused") else "running")
                         if stream else "idle",
                "bound_side": binding.get("side"),
                "person_id": binding.get("person_id", self.person_id),
                "detected_sides": list(found),
                "detected_channels": found,
                "topic": self._topics.get(instance_id, ""),
                "calibrated_sides": list(self._calibration),
                "last_target": stream.get("target"),
                "last_flexions": stream.get("flexions"),
                "last_command_ms": stream.get("last_command_ms"),
                "commands": stream.get("commands", 0),
                "rejects": list(self._rejects[-10:]),
                "error": self._last_error,
                "speed": min(255, round(self.speed * self.speed_ratio)),
                "torque": self.torque,
                "max_hz": self.max_hz,
                "max_step": self.max_step,
                "drive_tips": self.drive_tips,
                "drive_yaw": self.drive_yaw,
                "thumb_yaw_enabled": self.thumb_yaw_enabled,
                "mapping_mode": self.config.get("mapping_mode", "legacy"),
                "control_interface": self._descriptor_raw,
                "mapping": dict(stream.get("mapping", {})),
                "handedness_fallback": bool(stream.get("handedness_fallback")),
                "can_timeouts": int(stream.get("can_timeouts", 0)),
                "max_can_timeouts": self.max_can_timeouts,
                "min_hand_visibility": self.min_hand_visibility,
            }

        if action == "stop":
            if not self._stop_stream(instance_id):
                if self._streams:
                    raise ValueError("多张 servo 卡时必须传 instance_id")
                return {"state": "idle", "torque_released": True}
            return {"state": "idle", "torque_released": True,
                    "instance_id": instance_id}

        if action == "pause":
            with self._lock:
                stream = self._streams.get(instance_id)
                if stream is None:
                    return {"state": "idle", "message": "card is not running"}
                stream["paused"] = True
            self._release(instance_id)
            return {"state": "paused", "torque_released": True}

        if action == "resume":
            if args.get("confirm_motion") is not True:
                raise ValueError("resume 必须传入布尔值 confirm_motion=true")
            with self._lock:
                stream = self._streams.get(instance_id)
                if stream is None:
                    return {"state": "idle", "message": "card is not running"}
                stream["paused"] = False
                stream["last_data_monotonic"] = time.monotonic()
                stream["starved"] = False
                stream.pop("mapping", None)
                stream.pop("trajectory", None)
                stream.pop("target", None)
                stream.pop("last_mapping_monotonic", None)
                sink = stream.get("sink")
                if sink is not None:
                    sink.reset()
            self._energize(instance_id)
            return {"state": "running", "side": stream["side"]}

        if action == "start":
            topic = str(args.get("input_topic") or "")
            if not topic:
                return {"state": "error",
                        "error": "input_topic is required; wire a pose sensor/pose2d source"}
            binding = self._binding_for(instance_id)
            if args.get("bound_side") in ("left", "right"):
                binding["side"] = args["bound_side"]
            if args.get("person_id") not in (None, ""):
                binding["person_id"] = args["person_id"]
            if binding:
                with self._lock:
                    self._bindings[instance_id] = binding

            try:
                side, channel = self._side_for(instance_id)
            except Exception as error:  # noqa: BLE001
                return {"state": "error", "error": str(error)}
            ctrl = self._controller(instance_id, side, channel)
            owner = (id(self), instance_id)
            try:
                # The channel was resolved by discovery. The top-level config
                # may still name the old interface; use the resolved one.
                claim_motion(ctrl, owner, config={"can_channel": channel})
                with self.hand._bus_lock:
                    verify_hand_connection(ctrl.get())
            except Exception as error:  # noqa: BLE001
                release_motion(ctrl, owner)
                return {"state": "error", "error": str(error)}

            with self._lock:
                self._streams[instance_id] = {
                    "side": side, "channel": channel, "target": None,
                    "flexions": None, "accepted_flexions": None,
                    "thumb_w_lo": None, "thumb_w_hi": None,
                    "paused": True, "starved": False,
                    "last_data_monotonic": time.monotonic(),
                    "last_command_monotonic": 0.0, "last_command_ms": 0,
                    "commands": 0, "seq": 0,
                    "command_lock": threading.RLock(),
                    "sink": ControlSink(
                        self._descriptor,
                        lambda values, gripper, i=instance_id: self._apply_values(i, values),
                        on_watchdog=lambda i=instance_id: self._sink_watchdog(i),
                        on_abort=lambda i=instance_id: self._stop_stream(i)),
                }
                self._last_error = ""
                self._rejects.clear()
            try:
                self._subscribe(topic, instance_id)
            except Exception as error:  # noqa: BLE001
                self._stop_stream(instance_id)
                return {"state": "error", "error": f"subscribe failed: {error}"}
            return {"state": "armed", "input": topic, "side": side,
                    "message": "已订阅并待命，手未通电；确认安全后执行 resume 开始跟随",
                    "person_id": binding.get("person_id", self.person_id)}

        return None

    # ── pose stream ──────────────────────────────────────────────────────────

    def _subscribe(self, topic: str, instance_id: str = "_default"):
        from rclpy.node import Node
        from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                               ReliabilityPolicy)
        from std_msgs.msg import String

        if self._ros2 is None or self._ros2.ctx_core is None:
            raise RuntimeError("driver has no core-domain ROS context")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )
        safe = re.sub(r"[^A-Za-z0-9_]", "_", instance_id)[:40] or "default"
        with self._lock:
            old = self._nodes.pop(instance_id, None)
            self._topics[instance_id] = topic
        if old is not None:
            try:
                self._ros2.executor_core.remove_node(old)
            finally:
                old.destroy_node()
        node = Node(f"l20_servo_{safe}", context=self._ros2.ctx_core)
        node.create_subscription(
            String, topic,
            lambda message, i=instance_id: self._on_message(message, i), qos)
        node.create_timer(self.watchdog_ms / 2000.0, self._on_watchdog)
        node.create_timer(1.0 / self.control_hz, self._control_tick)
        self._ros2.executor_core.add_node(node)
        with self._lock:
            self._nodes[instance_id] = node

    def _reject(self, reason: str):
        with self._lock:
            self._rejects.append(reason)
            if len(self._rejects) > 50:
                del self._rejects[:-50]

    def _on_message(self, message, instance_id: str | None = None):
        try:
            payload = json.loads(message.data)
        except Exception as error:  # noqa: BLE001
            self._reject(f"undecodable payload: {error}")
            return
        self.accept(payload, instance_id)

    def _pose_candidates(self, payload: dict) -> list:
        """Return one sample per visible hand from a sensor/pose2d payload.

        The pose card appends two 21-point hand blocks to the COCO-17 body:
        left hand then right hand. Missing hands are filled with zero
        visibility, so an absent hand is rejected by ``min_hand_visibility``
        instead of being followed as a fist at (0, 0).
        """
        if not isinstance(payload, dict):
            raise ValueError("payload must be an object")

        # Kept only as a compatibility path for a canvas still wired to
        # hand_landmarks; the declared input is sensor/pose2d.
        if payload.get("schema") == "motus.hand/1":
            landmarks = payload.get("landmarks")
            if landmarks is None:
                raise ValueError("motus.hand/1 payload has no landmarks")
            stamp = payload.get("obs_stamp_ms") or payload.get("stamp_ms")
            if stamp is None:
                raise ValueError("motus.hand/1 payload has no capture timestamp")
            return [{
                "handedness": str(payload.get("handedness") or ""),
                "landmarks": landmarks,
                "flexions": payload.get("flexions"),
                "obs_ms": int(stamp), "person_id": None,
            }]

        persons = payload.get("persons")
        if not isinstance(persons, list):
            raise ValueError("expected sensor/pose2d payload with persons[]")
        timestamp = payload.get("timestamp")
        if timestamp is None:
            # Receipt time is not observation time: a queued/delayed frame
            # would look fresh and could move the hand. Refuse motion instead.
            raise ValueError("sensor/pose2d payload has no capture timestamp")
        obs_ms = int(float(timestamp) * 1000)

        names = payload.get("keypoint_names") or []
        offsets = {}
        for side in ("left", "right"):
            marker = f"{side}_hand_wrist"
            if marker in names:
                offsets[side] = names.index(marker)
        if len(offsets) != 2:
            # The published skeleton always carries names. The fallback only
            # keeps hand-built test payloads working; it is not a licence to
            # guess on an unrecognised producer.
            if not names and not offsets:
                offsets = {"left": 17, "right": 38}
            else:
                raise ValueError("sensor/pose2d payload has no named hand blocks")

        candidates = []
        for person in persons:
            if not isinstance(person, dict):
                continue
            if self.person_id is not None and \
                    str(person.get("id")) != str(self.person_id):
                continue
            keypoints = person.get("keypoints")
            if not isinstance(keypoints, (list, tuple)):
                continue
            for side in ("left", "right"):
                start = offsets[side]
                if start + 21 > len(keypoints):
                    continue
                points = keypoints[start:start + 21]
                landmarks = []
                for point in points:
                    if not isinstance(point, (list, tuple)) or len(point) < 2:
                        raise ValueError("hand keypoint must contain x and y")
                    z = float(point[2]) if len(point) > 2 else 1.0
                    landmarks.append([float(point[0]), float(point[1]), z])
                visibility = sum(p[2] for p in landmarks) / 21.0
                # An absent hand block is all zeros. It must never become a
                # candidate, or the calibrated path reports "no reliable
                # joints" instead of looking at the one visible hand.
                if visibility < 0.15:
                    continue
                if self._retargeter is None and visibility < self.min_hand_visibility:
                    continue
                candidates.append({
                    "handedness": side,
                    "landmarks": landmarks,
                    "flexions": (None if self._retargeter is not None
                                 else flexions_from_landmarks(landmarks)),
                    "obs_ms": obs_ms,
                    "person_id": person.get("id"),
                })
        if not candidates:
            raise ValueError(
                "sensor/pose2d payload has no visible hand keypoints; "
                "enable hands=true on the pose card")
        return candidates

    def accept(self, payload: dict, instance_id: str | None = None) -> bool:
        """Admit one pose sample. ROS-free, so it is directly testable.

        ``instance_id`` is supplied by the per-subscription callback. Without
        it, direct callers/tests retain the legacy all-stream behavior.
        """
        with self._lock:
            if instance_id is None:
                streams = dict(self._streams)
            else:
                stream = self._streams.get(instance_id)
                streams = {} if stream is None else {instance_id: stream}
        if not streams:
            return False

        try:
            candidates = self._pose_candidates(payload)
        except (ValueError, TypeError, IndexError, KeyError) as error:
            self._reject(str(error))
            return False

        now = time.monotonic()
        wrote = False
        for instance_id, stream in streams.items():
            if stream.get("paused"):
                continue
            stream["handedness_fallback"] = False
            side = stream["side"]
            person_id = self._binding_for(instance_id).get("person_id", self.person_id)
            selected_candidates = [c for c in candidates if person_id is None or
                                   str(c.get("person_id")) == str(person_id)]
            matches = [c for c in selected_candidates
                        if str(c["handedness"]).lower() == side]
            if len(matches) > 1:
                self._reject(f"multiple {side} hands; configure person_id")
                continue
            if not matches:
                other = [c for c in selected_candidates
                         if str(c["handedness"]).lower() and
                         str(c["handedness"]).lower() != side]
                if self.handedness_fallback and len(other) == 1:
                    # Back-of-hand views frequently flip the projected
                    # handedness. Retargeting is anatomical, so the single
                    # visible hand is a valid source for the bound side.
                    matches = other
                    stream["handedness_fallback"] = True
                else:
                    self._reject(f"no {side} hand in pose payload")
                    continue
            sample = matches[0]

            now_ms = int(time.time() * 1000)
            age = now_ms - int(sample["obs_ms"])
            if age < -1000 or age > self.max_obs_age_ms:
                self._reject(f"observation age {age} ms exceeds "
                             f"{self.max_obs_age_ms} ms")
                continue

            if self._trajectory is not None:
                if int(sample["obs_ms"]) <= stream.get("last_obs_ms", -1):
                    self._reject("duplicate or out-of-order pose observation")
                    continue
                if not self._retargeter.has_observation(sample["landmarks"]):
                    self._reject("no reliable joint observations")
                    continue
                if stream.get("starved"):
                    stream.pop("mapping", None)
                    stream.pop("trajectory", None)
                    stream.pop("target", None)

            # The watchdog detects a stale camera, not a skipped command.
            # Count this sample before throttling/mapping so a rejected frame
            # does not release torque and end the session.
            previous_valid = stream["last_data_monotonic"]
            stream["last_data_monotonic"] = now

            last_mapping = (stream.get("last_mapping_monotonic", 0.)
                            if self._trajectory is not None else stream["last_command_monotonic"])
            if now - last_mapping < 1.0 / self.max_hz:
                self._reject("throttled")
                continue

            flexions = dict(sample["flexions"] or {})
            if self._retargeter is not None:
                # The calibrated path measures each joint independently.
                # Do not route partial observations through legacy curls.
                flexions = {name: 0.0 for name in FINGER_NAMES}
            for name in FINGER_NAMES:
                gain = self.thumb_flexion_gain if name == "thumb" \
                    else self.flexion_gain
                if gain != 1.0 and name in flexions:
                    try:
                        flexions[name] = min(1.0, max(0.0,
                            float(flexions[name]) * gain))
                    except (TypeError, ValueError):
                        pass
            try:
                flexions = normalized_grasp(flexions, self.fist_reference)
            except ValueError as error:
                self._reject(str(error))
                continue
            live_for_gear = dict(flexions)

            # The deadband state is only committed after a command is actually
            # written. Otherwise a skipped/timed-out frame would still advance
            # the window and the retry of the same pose would be discarded as
            # "deadband", silently ending the motion.
            pending_accept = None
            if self.deadband > 0 and self._retargeter is None:
                accepted = stream.get("accepted_flexions")
                if accepted is None:
                    pending_accept = dict(flexions)
                else:
                    merged = dict(accepted)
                    for name in FINGER_NAMES:
                        if name not in flexions:
                            continue
                        new_value = float(flexions[name])
                        old_value = float(accepted.get(name, new_value))
                        if abs(new_value - old_value) >= self.deadband:
                            merged[name] = new_value
                    if merged == accepted:
                        self._reject("deadband")
                        continue
                    flexions = merged
                    pending_accept = dict(merged)

            thumb_override = None
            if self.thumb_from_landmarks and self._retargeter is None:
                weight = thumb_opposition_from_landmarks(sample["landmarks"])
                if self.thumb_adaptive:
                    weight, lo, hi = adaptive_weight(
                        weight, stream.get("thumb_w_lo"), stream.get("thumb_w_hi"))
                    stream["thumb_w_lo"] = lo
                    stream["thumb_w_hi"] = hi
                else:
                    weight = max(0.0, min(1.0,
                        weight * self.thumb_gain + self.thumb_bias))
                thumb_override = weight

            try:
                target = target_from_flexions(
                    flexions, *self._calibration[side],
                    gamma=self.flexion_gamma,
                    gear_flexions=live_for_gear,
                    thumb_override=thumb_override,
                    thumb_motion_limit=self.thumb_motion_limit,
                    drive_tips=self.drive_tips,
                    drive_yaw=self.drive_yaw,
                    thumb_yaw_enabled=self.thumb_yaw_enabled,
                )
                if self._retargeter is not None:
                    mapping = stream.setdefault("mapping", {})
                    if "reference" not in mapping:
                        try:
                            with self.hand._bus_lock:
                                mapping["reference"] = self._controllers[instance_id].get().get_positions_vector()
                        except Exception as error:
                            with self._lock:
                                self._last_error = f"position reference failed: {error}"
                            self._stop_stream(instance_id)
                            continue
                    target = self._retargeter.map(
                        sample["landmarks"], side, mapping,
                        now, mapping["reference"],
                        **({"source_time": int(sample["obs_ms"]) / 1000.}
                           if self._trajectory is not None else {}))
            except (ValueError, TypeError) as error:
                if self._trajectory is not None:
                    # Only valid mapped observations keep the motion watchdog
                    # alive; a high-confidence but degenerate skeleton cannot.
                    stream["last_data_monotonic"] = stream.get("last_valid_monotonic", previous_valid)
                self._reject(str(error))
                continue

            stream["last_valid_monotonic"] = now
            if self._trajectory is not None:
                stream["last_obs_ms"] = int(sample["obs_ms"])
                # Retain a valid target even if this CAN attempt times out;
                # the control timer can retry without another camera frame.
                stream["target"] = target
                stream["last_mapping_monotonic"] = now
                # The control timer must not starve new observations by always
                # writing just before a camera callback. Mapping and bus-write
                # throttles have independent clocks.
                if now - stream["last_command_monotonic"] < 1.0 / self.max_hz:
                    continue

            try:
                with stream["command_lock"]:
                    if self._streams.get(instance_id) is not stream:
                        continue
                    wrote = self._submit(instance_id, stream, target,
                                         int(sample["obs_ms"])) or wrote
            except TimeoutError as error:
                # One missed feedback frame is normal on this bus. Hold the
                # previous command and skip this tick instead of ending the
                # whole session; stop only after repeated failures.
                failures = stream.get("can_timeouts", 0) + 1
                stream["can_timeouts"] = failures
                if failures < self.max_can_timeouts:
                    self._reject(f"position feedback timeout {failures}/{self.max_can_timeouts}; retrying")
                    continue
                with self._lock:
                    self._last_error = f"连续 {failures} 次位置反馈超时：{error}"
                self._stop_stream(instance_id)
                self._reject(f"write failed after {failures} timeouts: {error}")
                continue
            except Exception as error:  # noqa: BLE001
                with self._lock:
                    self._last_error = f"{type(error).__name__}: {error}"
                self._stop_stream(instance_id)
                self._reject(f"write failed: {error}")
                continue

            stream.update({
                "target": target,
                "flexions": dict(sample["flexions"] or {}),
                "last_data_monotonic": now,
                "last_command_monotonic": now,
                "last_command_ms": now_ms,
                "commands": stream.get("commands", 0) + 1,
            })
            if pending_accept is not None:
                stream["accepted_flexions"] = pending_accept
        return wrote

    def _staged_command(self, stream, current, target, now):
        """Finger-first, thumb-last stepping bounded by stage_window_s."""
        others = [i for i in ACTIVE_MOTORS if i not in THUMB_MOTORS]
        pending = any(abs(target[i] - current[i]) > 18 for i in others)
        thumb_moving = max(abs(target[i] - current[i]) for i in THUMB_MOTORS) > 8
        stage_since = stream.get("stage_since")
        if pending and thumb_moving:
            if stage_since is None:
                stage_since = stream["stage_since"] = now
        else:
            stream["stage_since"] = None
            stage_since = None
        active = (stage_since is not None
                  and now - stage_since < self.stage_window_s)
        if self._trajectory is not None:
            goal = list(target)
            if self.thumb_last_step and active:
                for motor in THUMB_MOTORS:
                    goal[motor] = current[motor]
            command, pending = self._trajectory.propose(
                stream["side"], current, goal, stream.get("trajectory", {}), now)
            stream["pending_trajectory"] = pending
            return command
        return staged_step(current, target, self.max_step,
                           thumb_last=self.thumb_last_step, stage=active)

    def _control_tick(self):
        """Tick the shared sink and fill gaps between sparse pose updates."""
        now = time.monotonic()
        with self._lock:
            streams = dict(self._streams)
        for instance_id, stream in streams.items():
            try:
                with stream.setdefault("command_lock", threading.RLock()):
                    if self._streams.get(instance_id) is not stream:
                        continue
                    sink = stream.get("sink")
                    if sink is not None:
                        # Watchdog ticks independently of pose freshness and
                        # paused state; its callback owns release/resume.
                        outcome = sink.tick()
                        if outcome is not None:
                            self._reject(f"{outcome.verdict.value}: {outcome.reason}")
                    if stream.get("paused") or stream.get("starved"):
                        continue
                    target = stream.get("target")
                    if target is None:
                        continue
                    if now - stream.get("last_data_monotonic", 0.0) > self.watchdog_ms / 1000.0:
                        continue
                    if now - stream.get("last_command_monotonic", 0.0) < 1.0 / self.max_hz:
                        continue
                    if sink is not None:
                        applied = self._submit(
                            instance_id, stream, target,
                            int(stream.get("last_obs_ms", int(time.time() * 1000))),
                            stamp_ms=int(time.time() * 1000))
                    else:
                        self._apply_values(instance_id, target)
                        applied = True
                    if applied:
                        stream["last_command_monotonic"] = now
            except TimeoutError as error:
                failures = stream.get("can_timeouts", 0) + 1
                stream["can_timeouts"] = failures
                if failures >= self.max_can_timeouts:
                    self._last_error = f"连续 {failures} 次位置反馈超时：{error}"
                    self._stop_stream(instance_id)
                    continue
            except Exception as error:  # noqa: BLE001
                self._last_error = f"{type(error).__name__}: {error}"
                self._stop_stream(instance_id)
                continue

    def _on_watchdog(self):
        # Separate timer kept for compatibility with lifecycle tests; actual
        # hold/escalation state lives in ControlSink and is ticked here.
        with self._lock:
            streams = dict(self._streams)
        for instance_id, stream in streams.items():
            with stream.setdefault("command_lock", threading.RLock()):
                if self._streams.get(instance_id) is not stream:
                    continue
                sink = stream.get("sink")
                if sink is not None:
                    outcome = sink.tick()
                    if outcome is not None:
                        self._reject(f"{outcome.verdict.value}: {outcome.reason}")
                elif (not stream.get("paused") and
                      not stream.get("starved") and
                      time.monotonic() - stream["last_data_monotonic"] > self.watchdog_ms / 1000.0):
                    self._sink_watchdog(instance_id)

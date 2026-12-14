"""L20 Lite pose2d hand_imitate card: calibrated mapping, raw-step clamp,
explicit motion confirmation. Streams through the hand card's shared bus."""

from __future__ import annotations
import json, logging, math, threading, time
from common.control import ControlSink, Verdict
from common.vendor_runtime import action_schema, tool
from modbus_client import JOINT_COUNT
from modbus_device import SPEED_RATIOS, confirm_motion_ok, joint_speeds
from pose2d_flexions import HAND_SLICES, pose2d_flexions

PREFIX = "hand_imitate"
logger = logging.getLogger("linkerhand.l20_lite.hand_imitate")
POSE_INPUT_CONTRACT = {
    "id": "motus.pose2d.timestamped/1",
    "format": "sensor/pose2d",
    "required": ["persons", "timestamp"],
    "timestamp": "finite positive Unix capture seconds; same host clock",
    "hands": "59 keypoints: body17, left21, right21; a visible bound hand gates motion, not energizing",
    "visibility": "checked per frame; invisible hand means no position command",
    "validation": "recent timestamped sample required before energizing; no receive-time fallback",
}
FLEX_DESCRIPTOR = {
    "control_interface": "motus.control/1",
    "mode": "joint_position",
    "dof": 5,
    "joint_names": ["thumb", "index", "middle", "ring", "pinky"],
    "units": {"angle": "normalized"},
    "limits": {"lower": [0.0] * 5, "upper": [1.0] * 5, "max_delta_per_step": [1.0] * 5},
    "rate": {"max_hz": 20, "expected_hz": 10, "watchdog_ms": 1000, "max_obs_age_ms": 500},
    "force_torque": None,
}
FLEX_SOURCE = f"mcp__driver__{PREFIX}"
FLEXION_JOINTS = {"thumb": 0, "index": 2, "middle": 3, "ring": 4, "pinky": 5}
# Thumb sway/roll endpoints at full opposition, in raw protocol units.
THUMB_OPPOSE_SWAY, THUMB_OPPOSE_ROLL = 28, 172
MAX_BASE_SPEED = 110
_LM_FINGER_TIPS, _LM_PALM = (8, 12, 16, 20), (0, 5, 9, 13, 17)


def _raw_pose(values, name: str) -> list:
    if not isinstance(values, (list, tuple)) or len(values) != JOINT_COUNT:
        raise ValueError(f"{name} must contain {JOINT_COUNT} position values")
    try:
        pose = [int(v) for v in values]
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must contain integers 0..255") from error
    if any(v < 0 or v > 255 for v in pose):
        raise ValueError(f"{name} values must be in 0..255")
    return pose


def adaptive_weight(value: float, lo, hi, min_span: float = 0.15):
    w = max(0.0, min(1.0, float(value)))
    lo = w if lo is None else min(float(lo), w)
    hi = w if hi is None else max(float(hi), w)
    span = hi - lo
    if span < min_span:
        return None, lo, hi
    return (w - lo) / span, lo, hi


def thumb_opposition_from_landmarks(
    landmarks,
    *,
    palm_open=2.0,
    palm_fist=0.6,
    mouth_open=0.8,
    mouth_fist=0.1,
    pinch_ratio=1.3,
    pinch_fist=0.3,
) -> float:
    try:
        if len(landmarks) != 21:
            raise ValueError("landmarks must have 21 points")
        p = [[float(v[0]), float(v[1])] for v in landmarks]
        scale = math.hypot(p[9][0] - p[0][0], p[9][1] - p[0][1])
        if scale < 1e-6:
            raise ValueError("degenerate palm scale")
        cx = sum(p[i][0] for i in _LM_PALM) / len(_LM_PALM)
        cy = sum(p[i][1] for i in _LM_PALM) / len(_LM_PALM)
        tip = p[4]
        to_palm = math.hypot(tip[0] - cx, tip[1] - cy) / scale
        ax, ay = p[5]
        bx, by = p[17]
        vx, vy = bx - ax, by - ay
        vv = vx * vx + vy * vy
        if vv < 1e-12:
            raise ValueError("degenerate palm mouth")
        mouth = abs(vx * (tip[1] - ay) - vy * (tip[0] - ax)) / math.sqrt(vv) / scale
        nearest = min(math.hypot(tip[0] - p[i][0], tip[1] - p[i][1]) for i in _LM_FINGER_TIPS) / scale
    except (ValueError, TypeError, IndexError, KeyError, ZeroDivisionError):
        return 0.0

    def norm(value, open_v, fist_v):
        return max(0.0, min(1.0, (open_v - value) / max(open_v - fist_v, 1e-6)))

    base = 0.6 * norm(to_palm, palm_open, palm_fist) + 0.4 * norm(mouth, mouth_open, mouth_fist)
    return float(max(base, norm(nearest, pinch_ratio, pinch_fist)))


def target_from_flexions(
    flexions: dict,
    open_pose: list,
    fist_pose: list,
    gamma=1.0,
    gear_flexions=None,
    thumb_root_fist=None,
    thumb_override=None,
    thumb_travel=1.0,
    thumb_sway_travel=None,
    thumb_roll_travel=None,
    thumb_roll_lead=0.5,
) -> list:
    if not isinstance(flexions, dict):
        raise ValueError("flexions must be an object")
    target = list(open_pose)
    travel = max(0.0, min(1.0, float(thumb_travel)))
    sway_travel = travel if thumb_sway_travel is None else max(0.0, min(1.0, float(thumb_sway_travel)))
    roll_travel = travel if thumb_roll_travel is None else max(0.0, min(1.0, float(thumb_roll_travel)))
    gear = gear_flexions if gear_flexions is not None else flexions
    thumb_weight = (
        max(0.0, min(1.0, float(thumb_override))) ** gamma
        if thumb_override is not None
        else max(0.0, min(1.0, float(gear.get("thumb", 0.0)))) ** gamma
    )
    for name, index in FLEXION_JOINTS.items():
        value = gear.get(name) if name == "thumb" else flexions.get(name)
        if value is None:
            raise ValueError(f"flexions missing {name}")
        if isinstance(value, bool):
            raise ValueError(f"flexions.{name} must be a number in 0..1")
        try:
            curl = float(value)
        except (TypeError, ValueError) as error:
            raise ValueError(f"flexions.{name} must be a number in 0..1") from error
        if not 0.0 <= curl <= 1.0:
            raise ValueError(f"flexions.{name} must be in 0..1, got {curl}")
        low, high = open_pose[index], fist_pose[index]
        if name == "thumb" and index == 0:
            high = low + travel * ((thumb_root_fist if thumb_root_fist is not None else high) - low)
        weight = thumb_weight if name == "thumb" else curl**gamma
        target[index] = max(0, min(255, round(low + weight * (high - low))))
    sway_end = open_pose[1] + sway_travel * (THUMB_OPPOSE_SWAY - open_pose[1])
    roll_end = open_pose[9] + roll_travel * (THUMB_OPPOSE_ROLL - open_pose[9])
    lead = max(0.0, min(1.0, float(thumb_roll_lead)))
    oppose = (1.0 - lead) * thumb_weight + lead * (thumb_weight**0.5)
    target[1] = max(0, min(255, round(open_pose[1] + oppose * (sway_end - open_pose[1]))))
    target[9] = max(0, min(255, round(open_pose[9] + oppose * (roll_end - open_pose[9]))))
    return target


def normalized_grasp(flexions: dict, fist_reference: float) -> dict:
    if not 0.05 <= fist_reference <= 1.0:
        raise ValueError("fist_reference must be in 0.05..1.0")
    return {
        name: min(1.0, max(0.0, float(flexions.get(name, 0.0)) / fist_reference)) for name in FLEXION_JOINTS
    }


def _age_stats(ages: list) -> dict:
    if not ages:
        return {"samples": 0, "last": None, "max": None, "p99": None}
    ordered = sorted(ages)
    return {
        "samples": len(ages),
        "last": ages[-1],
        "max": ordered[-1],
        "p99": ordered[min(len(ordered) - 1, int(len(ordered) * 0.99))],
    }


def clamp_step(current: list, target: list, max_step: int) -> list:
    return [c + max(-max_step, min(max_step, t - c)) for c, t in zip(current, target)]


def _bool_config(value, name):
    if not isinstance(value, bool): raise ValueError(f"servo.{name} must be a boolean")
    return value
def _number(value, lo, hi, name, cast=float):
    if isinstance(value, bool):
        raise ValueError(f"hand_imitate.{name} must be a number, not a boolean")
    try:
        result = cast(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"hand_imitate.{name} must be a number") from error
    if not lo <= result <= hi:
        raise ValueError(f"hand_imitate.{name} must be in {lo}..{hi}")
    return result


class HandImitatePlugin:
    PREFIX = PREFIX

    def __init__(self, hand, config: dict, ros2=None):
        self.hand, self.config, self._ros2 = hand, config, ros2
        # The hand owns the bus and its command lock; this card registers as a
        # streaming peer so explicit motion pre-empts it.
        self._command_lock = hand.command_lock
        self._lock = threading.RLock()
        self._bindings, self._person_lock, self._person_seen = {}, {}, {}
        self._connections, self._streams, self._nodes, self._topics = {}, {}, {}, {}
        self._last_error, self._rejects = "", []
        self.speed = self._setting(config.get("speed", MAX_BASE_SPEED), "speed")
        if self.speed > MAX_BASE_SPEED:
            raise ValueError(
                f"hand_imitate.speed base must not exceed {MAX_BASE_SPEED}; speed_ratio is applied separately"
            )
        self.speed_ratio = _number(config.get("speed_ratio", 1.5), 1.0, 3.0, "speed_ratio")
        if self.speed_ratio not in set(SPEED_RATIOS.values()):
            raise ValueError("speed_ratio must be one of " + "/".join(sorted(SPEED_RATIOS)))
        self.torque = self._setting(config.get("torque", 100), "torque")
        self.max_hz = _number(config.get("max_hz", 10), 1e-6, 20.0, "max_hz")
        self.max_step = _number(config.get("max_step", 8), 1, 255, "max_step", int)
        self.thumb_adaptive = _bool_config(config.get("thumb_adaptive", True), "thumb_adaptive")
        self.thumb_from_landmarks = _bool_config(config.get("thumb_from_landmarks", True), "thumb_from_landmarks")
        self.thumb_gain = _number(config.get("thumb_gain", 1.0), 1.0, 10.0, "thumb_gain")
        self.thumb_bias = _number(config.get("thumb_bias", 0.0), -1.0, 1.0, "thumb_bias")
        self.thumb_root_fist = config.get("thumb_root_fist", None)
        if self.thumb_root_fist is not None:
            self.thumb_root_fist = _number(self.thumb_root_fist, 0, 255, "thumb_root_fist", int)
        self.thumb_travel = _number(config.get("thumb_travel", 0.6), 0.0, 1.0, "thumb_travel")
        self.thumb_roll_lead = _number(config.get("thumb_roll_lead", 0.5), 0.0, 1.0, "thumb_roll_lead")
        self.thumb_sway_travel, self.thumb_roll_travel = config.get("thumb_sway_travel"), config.get(
            "thumb_roll_travel"
        )
        for key in ("thumb_sway_travel", "thumb_roll_travel"):
            value = getattr(self, key)
            if isinstance(value, bool) or (value is not None and not 0.0 <= float(value) <= 1.0):
                raise ValueError(f"hand_imitate.{key} must be a number in 0..1")
        props = (
            ("fist_reference", 0.6, 0.05, 1.0, float),
            ("flexion_gain", 1.0, 1.0, 10.0, float),
            ("flexion_gamma", 1.0, 0.05, 2.0, float),
            ("angle_deadband_deg", 10.0, 0.0, 45.0, float),
            ("watchdog_ms", 600, 100, 5000, int),
            ("max_obs_age_ms", 500, 50, 5000, int),
            ("future_tolerance_ms", 50, 0, 500, int),
            ("min_hand_visibility", 0.5, 0.0, 1.0, float),
        )
        for key, default, lo, hi, cast in props:
            setattr(self, key, _number(config.get(key, default), lo, hi, key, cast))
        self.deadband = self.angle_deadband_deg / 180.0
        self._descriptor = dict(FLEX_DESCRIPTOR)
        # Curl admission precedes nonlinear vendor mapping. Raw motor steps
        # must be bounded against measured positions after that mapping.
        self._descriptor["limits"] = dict(FLEX_DESCRIPTOR["limits"])
        self._descriptor["rate"] = dict(
            FLEX_DESCRIPTOR["rate"], watchdog_ms=self.watchdog_ms, max_obs_age_ms=self.max_obs_age_ms
        )
        self._calibration = {}
        for side in ("left", "right"):
            open_pose, fist_pose = config.get(f"{side}_open_pose"), config.get(f"{side}_fist_pose")
            if open_pose is None and fist_pose is None:
                continue
            if open_pose is None or fist_pose is None:
                raise ValueError(f"{side} hand_imitate needs both open and fist poses")
            self._calibration[side] = (
                _raw_pose(open_pose, f"{side}_open_pose"),
                _raw_pose(fist_pose, f"{side}_fist_pose"),
            )
        if not self._calibration:
            raise ValueError("hand_imitate needs left_open_pose/fist_pose or right_open_pose/fist_pose")
        hand.register_stream_peer(self)

    def is_moving(self) -> bool:
        with self._lock:
            return any(not s.get("paused") for s in self._streams.values())

    def pause_all_streams(self, reason: str) -> None:
        """Pre-emption by the hand that owns this bus, for an explicit motion.
        Not a card-to-card call: it never goes through dispatch()."""
        with self._command_lock:
            with self._lock:
                instances = list(self._streams)
            if instances:
                logger.info("hand_imitate paused by %s", reason)
            for instance_id in instances:
                self._pause(instance_id)

    @staticmethod
    def _setting(value, name):
        if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= 255:
            raise ValueError(f"{name} must be an integer in 1..255")
        return value

    def get_tool(self) -> dict:
        schema = action_schema(
            {
                "stop": ([], "停止跟随并立即释放力矩"),
                "pause": ([], "暂停跟随并释放力矩；保留绑定"),
                "execute": (["confirm_motion"], "开始跟随；确认 true 后上电，需先启动画布"),
                "resume": (["confirm_motion"], "仅恢复已暂停的跟随"),
                "info": ([], "只读查看绑定、检测到的手、最近目标与拒绝原因"),
                "config": (["bound_side"], "绑定到左手或右手；保存配置不会运动"),
            },
            {
                "confirm_motion": {
                    "type": "boolean",
                    "enum": [True, False],
                    "description": "确认为 true 才可运动；点 start(execute) 或 resume 时需要",
                },
                "input_topic": {
                    "type": "string",
                    "description": "ROS2 话题，需连接上游 pose 卡的 sensor/pose2d 骨架输出（pose 需开 hands）",
                },
                "bound_side": {"type": "string", "enum": ["left", "right"]},
                "instance_id": {"type": "string"},
            },
        )
        schema["properties"]["action"].update(
            {
                "title": "hand_imitate",
                "enum": ["execute", "pause", "resume", "stop", "info", "config"],
                "oneOf": [
                    {"const": a, "title": t}
                    for a, t in (
                        ("execute", "start"),
                        ("pause", "pause"),
                        ("resume", "resume"),
                        ("stop", "stop"),
                        ("info", "info"),
                        ("config", "config"),
                    )
                ],
            }
        )
        schema["properties"]["confirm_motion"].update(
            {
                "title": "运动确认",
                "enum": [True, False],
                "description": "确认为 true 才可运动；点 start(execute) 或 resume 时需要",
            }
        )
        schema.update(
            {
                "x-is-dangerous": True,
                "x-hooks": {
                    "on_interrupt_motion": {"action": "stop"},
                    "on_interrupt_all": {"action": "stop"},
                },
            }
        )
        definition = tool(
            PREFIX,
            "actuator",
            "手部视觉连续跟随：订阅带时间戳的 pose2d 骨架（pose 需开 hands），计算五指弯曲量，按已标定姿态映射到 L20 Lite 关节；确认后运动，丢失数据自动松手。",
            schema,
            topic_in=[
                {
                    "format": "sensor/pose2d",
                    "desc": "Timestamped pose2d only: Unix capture timestamp required, hands:true",
                    "contract": dict(POSE_INPUT_CONTRACT),
                }
            ],
        )
        definition.update(
            {
                "title": "L20 Lite 视觉跟随",
                "multiInstance": True,
                "configSchema": {
                    "type": "object",
                    "properties": {
                        "bound_side": {
                            "type": "string",
                            "enum": ["left", "right"],
                            "scope": "instance",
                            "title": "绑定灵巧手",
                            "description": "这张卡绑定左手或右手；pose2d 里只有这只手的点在动时才驱动，另一只手不动",
                        }
                    },
                },
            }
        )
        return definition

    def start(self):
        pass

    def stop(self):
        with self._command_lock:
            self._stop_streams()

    def _connection(self, instance_id, side, port):
        with self._lock:
            connection = self._connections.get(instance_id)
            if connection is not None and (connection.port != port or connection.side != side):
                connection.close()
                connection = None
            if connection is None:
                connection = self.hand.open_connection(side, port)
                self._connections[instance_id] = connection
            return connection

    def _side_for(self, instance_id):
        side, found = self._bindings.get(instance_id), self.hand._discover()
        if side is None:
            if len(found) != 1:
                raise RuntimeError("检测到 0 只或多只手；请在实例配置里选择 bound_side")
            side = next(iter(found))
        if side not in found:
            raise RuntimeError(f"绑定的 {side} 手未连接")
        if side not in self._calibration:
            raise RuntimeError(f"{side} 手没有视觉跟随所需的 open/fist 标定")
        if found.get(side) is None:
            raise RuntimeError(f"{side} 手的串口未知")
        return side, found[side]

    def _pause(self, instance_id) -> bool:
        """Disarm one stream and drop torque. False when it was not running."""
        with self._lock:
            stream = self._streams.get(instance_id)
            if stream is None:
                return False
            stream.update(paused=True, energized=False)
        self._release(instance_id)
        return True

    def _release(self, instance_id):
        with self.hand._bus_lock:
            connection = self._connections.get(instance_id)
            if connection is not None and connection._client is not None:
                try:
                    connection._client.set_torques([0] * JOINT_COUNT)
                except Exception:
                    pass

    def _energize(self, instance_id):
        with self.hand._bus_lock:
            connection = self._connections.get(instance_id)
            if connection is not None and connection._client is not None:
                connection._client.set_speeds(joint_speeds(min(255, round(self.speed * self.speed_ratio))))
                connection._client.set_torques([self.torque] * JOINT_COUNT)

    def _stop_streams(self):
        with self._lock:
            streams = list(self._streams)
            self._streams.clear()
            self._person_lock.clear()
            self._person_seen.clear()
        for instance_id in streams:
            self._release(instance_id)
        with self._lock:
            for connection in self._connections.values():
                try:
                    connection.close()
                except Exception:
                    pass
            self._connections.clear()
        self._close_node()

    def _close_node(self, instance_id=None):
        with self._lock:
            if instance_id is None:
                nodes, self._nodes, self._topics = list(self._nodes.values()), {}, {}
            else:
                node = self._nodes.pop(instance_id, None)
                self._topics.pop(instance_id, None)
                nodes = [node] if node is not None else []
        for node in nodes:
            try:
                (
                    self._ros2.executor_core.remove_node(node)
                    if self._ros2 is not None and self._ros2.executor_core is not None
                    else None
                )
            finally:
                node.destroy_node()

    def _observed_thumb_range(self):
        with self._lock:
            stream = next(iter(self._streams.values()), None)
        return None if stream is None else [stream.get("thumb_w_lo"), stream.get("thumb_w_hi")]

    def _resolve_instance(self, instance_id):
        if instance_id and instance_id in self._streams:
            return instance_id
        with self._lock:
            if not self._streams:
                return instance_id
            if len(self._streams) == 1:
                return next(iter(self._streams))
        return instance_id

    def dispatch(self, action: str, args: dict):
        with self._command_lock:
            return self._dispatch(action, args)

    def _dispatch(self, action: str, args: dict):
        args = dict(args or {})
        raw_id = str(args.get("instance_id") or "")
        instance_id = (
            self._resolve_instance(raw_id) if action in ("execute", "pause", "resume", "info") else raw_id
        )
        if action == "config":
            side = args.get("bound_side")
            if not instance_id or side not in ("left", "right"):
                raise ValueError("instance_id and bound_side (left/right) are required")
            with self._lock:
                if instance_id in self._streams and self._bindings.get(instance_id) != side:
                    raise RuntimeError("cannot change binding while following")
                other = next(
                    (
                        iid
                        for iid, bound in self._bindings.items()
                        if iid != instance_id and bound == side and iid in self._streams
                    ),
                    None,
                )
                if other is not None:
                    raise ValueError(f"{side} hand is already bound to another live card")
                self._bindings[instance_id] = side
            return {"state": "configured", "instance_id": instance_id, "bound_side": side}
        if action == "info":
            found = self.hand._discover()
            with self._lock:
                stream, side = dict(self._streams.get(instance_id) or {}), self._bindings.get(instance_id)
            return {
                "state": (
                    (
                        ("paused" if stream.get("activated") else "armed")
                        if stream.get("paused")
                        else "running"
                    )
                    if stream
                    else "idle"
                ),
                "bound_side": side,
                "detected_sides": list(found),
                "detected_count": len(found),
                "topic": self._topics.get(instance_id, ""),
                "topic_in": (
                    [{"format": "sensor/pose2d", "topic": self._topics[instance_id]}]
                    if instance_id in self._topics
                    else []
                ),
                "control_stream": (stream.get("sink").stats() if stream.get("sink") is not None else None),
                "control_interface": dict(self._descriptor),
                "calibrated_sides": list(self._calibration),
                "last_target": stream.get("target"),
                "last_flexions": stream.get("flexions"),
                "last_command_ms": stream.get("last_command_ms"),
                "obs_age_ms": _age_stats(stream.get("obs_ages_ms") or []),
                "input_contract": dict(POSE_INPUT_CONTRACT),
                "input_error": stream.get("input_error", "waiting for timestamped pose2d"),
                "hand_error": stream.get("hand_error"),
                "energized": bool(stream.get("energized")),
                "commands": stream.get("commands", 0),
                "rejects": list(self._rejects[-10:]),
                "error": self._last_error,
            }
        if action == "stop":
            self._stop_streams()
            return {"state": "idle", "torque_released": True}
        if action == "pause":
            if not self._pause(instance_id):
                return {"state": "idle", "message": "card is not running"}
            return {"state": "paused", "torque_released": True}
        if action in ("execute", "resume"):
            if not confirm_motion_ok(args):
                return {"state": "error", "error": f"{action} requires confirm_motion: true"}
            if self.hand.is_moving():
                return {"state": "error", "error": "hand/hand_gesture 正在运动；请先等待动作结束"}
            with self._lock:
                stream = self._streams.get(instance_id)
                if stream is None:
                    return {"state": "error", "error": "请先连接 pose 并启动画布"}
                if action == "resume" and not stream.get("activated"):
                    return {"state": "error", "error": "尚未开始跟随，请选择开始跟随"}
                if not stream.get("paused"):
                    return {"state": "running", "side": stream["side"]}
                stamp = stream.get("input_stamp_ms")
                age = int(time.time() * 1000) - stamp if stamp is not None else None
                if (
                    stream.get("input_error")
                    or age is None
                    or not -self.future_tolerance_ms <= age <= self.max_obs_age_ms
                ):
                    return {
                        "state": "error",
                        "error": "Input contract not ready: "
                        + (stream.get("input_error") or "no fresh timestamped pose2d"),
                        "input_contract": dict(POSE_INPUT_CONTRACT),
                    }
                stream.update(
                    {
                        "paused": False,
                        "starved": False,
                        "activated": True,
                        "confirmed": True,
                        "last_data_monotonic": time.monotonic(),
                    }
                )
            try:
                self._energize(instance_id)
                stream["energized"] = True
            except Exception:
                stream.update(paused=True, confirmed=False)
                self._release(instance_id)
                raise
            return {"state": "running", "side": stream["side"], "energized": True}
        if action != "start":
            return None
        with self._lock:
            existing = self._streams.get(instance_id)
        if existing is not None:
            return {
                "state": "ready",
                "armed": bool(existing.get("paused")),
                "running": not existing.get("paused"),
                "input": self._topics.get(instance_id, ""),
                "side": existing["side"],
                "message": "already started; no duplicate subscription",
            }
        topic = str(args.get("input_topic") or "")
        if not topic:
            return {"state": "error", "error": "input_topic is required; wire a sensor/pose2d source"}
        side, port = self._side_for(instance_id)
        connection = self._connection(instance_id, side, port)
        with self.hand._bus_lock:
            connection.get().get_positions()
        with self._lock:
            self._streams[instance_id] = {
                "side": side,
                "port": port,
                "target": None,
                "flexions": None,
                "accepted_flexions": None,
                "thumb_w_lo": None,
                "thumb_w_hi": None,
                "starved": False,
                "paused": True,
                "confirmed": False,
                "energized": False,
                "last_data_monotonic": time.monotonic(),
                "last_command_monotonic": 0.0,
                "last_command_ms": 0,
                "commands": 0,
                "sink_seq": 0,
                "sink": None,
            }
            self._last_error, self._rejects = "", []
            self._streams[instance_id]["sink"] = ControlSink(
                self._descriptor,
                lambda values, gripper, iid=instance_id: self._record_admitted(iid, values),
                on_watchdog=lambda iid=instance_id: self._sink_watchdog(iid),
                on_abort=lambda iid=instance_id: self._sink_abort(iid),
            )
        try:
            self._subscribe(topic, instance_id)
        except Exception as error:
            self._stop_streams()
            return {"state": "error", "error": f"subscribe failed: {error}"}
        fields = "max_hz watchdog_ms max_step thumb_gain thumb_travel thumb_sway_travel thumb_roll_travel thumb_roll_lead angle_deadband_deg speed_ratio flexion_gain flexion_gamma fist_reference thumb_root_fist thumb_from_landmarks thumb_adaptive thumb_bias".split()
        return {
            "state": "ready",
            "armed": True,
            "input": topic,
            "side": side,
            "message": "Subscribed, torque off; waiting for timestamped pose2d contract validation before Start",
            "input_contract": dict(POSE_INPUT_CONTRACT),
            **{key: getattr(self, key) for key in fields},
            "thumb_observed_range": self._observed_thumb_range(),
        }

    def _subscribe(self, topic, instance_id):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        if self._ros2 is None or self._ros2.ctx_core is None:
            raise RuntimeError("driver has no core-domain ROS context")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )
        node = Node("l20_lite_hand_imitate", context=self._ros2.ctx_core)
        node.create_subscription(String, topic, lambda msg, iid=instance_id: self._on_message(msg, iid), qos)
        node.create_timer(0.5, self._on_watchdog)
        self._ros2.executor_core.add_node(node)
        with self._lock:
            self._nodes[instance_id], self._topics[instance_id] = node, topic

    def _reject(self, reason):
        with self._lock:
            self._rejects.append(reason)
            if len(self._rejects) > 50:
                del self._rejects[:-50]

    def _on_message(self, message, instance_id):
        try:
            payload = json.loads(message.data)
        except Exception as error:
            self._reject(f"undecodable payload: {error}")
            return
        self.accept(payload, instance_id=instance_id)

    def _record_admitted(self, instance_id, values):
        with self._lock:
            stream = self._streams.get(instance_id)
            if stream is not None:
                stream["admitted"] = tuple(float(v) for v in values)

    def _sink_watchdog(self, instance_id):
        self._release(instance_id)
        with self._lock:
            stream = self._streams.get(instance_id)
            if stream is not None:
                stream.update(starved=True, energized=False)
            self._last_error = f"手部视觉数据超过 {self.watchdog_ms} ms 未更新，已释放力矩"
        self._reject("control watchdog")

    def _sink_abort(self, instance_id):
        # Shared sink's escalation is stood-down, not latched: release torque but
        # keep subscription/sink so the next fresh admitted frame resumes.
        self._sink_watchdog(instance_id)

    def _apply_flexions(self, instance_id, stream, payload, values, now, now_ms, side_flexions=None) -> bool:
        flexions = {name: float(v) for name, v in zip(("thumb", "index", "middle", "ring", "pinky"), values)}
        for name in FLEXION_JOINTS:
            gain = self.thumb_gain if name == "thumb" else self.flexion_gain
            if gain != 1.0 and name in flexions:
                try:
                    flexions[name] = min(1.0, max(0.0, float(flexions[name]) * gain))
                except (TypeError, ValueError):
                    pass
        flexions = normalized_grasp(flexions, self.fist_reference)
        live_for_gear = dict(flexions)
        if self.deadband > 0:
            accepted = stream.get("accepted_flexions")
            if accepted is None:
                stream["accepted_flexions"] = dict(flexions)
            else:
                merged = dict(accepted)
                for name in FLEXION_JOINTS:
                    if name not in flexions:
                        return False
                    new_value, old_value = float(flexions[name]), float(accepted.get(name, flexions[name]))
                    if abs(new_value - old_value) >= self.deadband:
                        merged[name] = new_value
                if merged == accepted and not stream.get("pending_target"):
                    self._reject("deadband")
                    return False
                flexions, stream["accepted_flexions"] = merged, dict(merged)
        thumb_override = None
        if self.thumb_from_landmarks:
            raw_lm = payload.get("landmarks") or stream.get("hand_landmarks")
            if raw_lm:
                w = thumb_opposition_from_landmarks(raw_lm)
                if self.thumb_adaptive:
                    w, lo, hi = adaptive_weight(w, stream.get("thumb_w_lo"), stream.get("thumb_w_hi"))
                    stream["thumb_w_lo"], stream["thumb_w_hi"] = lo, hi
                    if w is None:
                        w = stream.get("thumb_override")
                else:
                    w = max(0.0, min(1.0, w * self.thumb_gain + self.thumb_bias))
                if w is not None:
                    thumb_override = w
                    stream["thumb_override"] = w
        try:
            target = target_from_flexions(
                flexions,
                *self._calibration[stream["side"]],
                gamma=self.flexion_gamma,
                gear_flexions=live_for_gear,
                thumb_root_fist=self.thumb_root_fist,
                thumb_override=thumb_override,
                thumb_travel=self.thumb_travel,
                thumb_sway_travel=self.thumb_sway_travel,
                thumb_roll_travel=self.thumb_roll_travel,
                thumb_roll_lead=self.thumb_roll_lead,
            )
        except ValueError as error:
            self._reject(str(error))
            return False
        try:
            with self.hand._bus_lock:
                connection = self._connections.get(instance_id)
                if connection is None:
                    self._reject("connection missing")
                    return False
                client = connection.get()
                current = client.get_positions()
                if len(current) != JOINT_COUNT:
                    raise ValueError(f"device returned {len(current)} positions")
                command = clamp_step(current, target, self.max_step)
                client.set_positions(command)
                stream["pending_target"] = command != target
        except Exception as error:
            with self._lock:
                self._last_error = f"{type(error).__name__}: {error}"
            self._release(instance_id)
            self._stop_streams()
            self._reject(f"write failed: {error}")
            return False
        with self._lock:
            stream.update(
                {
                    "target": target,
                    "flexions": dict(side_flexions if side_flexions is not None else flexions),
                    "last_data_monotonic": now,
                    "last_command_monotonic": now,
                    "last_command_ms": now_ms,
                    "commands": stream.get("commands", 0) + 1,
                }
            )
        return True

    @staticmethod
    def _pose2d_persons(payload):
        if not isinstance(payload, dict):
            return [], 0
        persons = payload.get("persons")
        if not isinstance(persons, list) or not persons:
            return [], 0
        raw = payload.get("timestamp")
        if isinstance(raw, bool) or not isinstance(raw, (int, float)):
            return [], 0
        if not math.isfinite(raw) or raw <= 0:
            return [], 0
        stamp = int(float(raw) * 1000)
        return (persons, stamp) if stamp > 0 else ([], 0)

    def _hand_visible(self, kps, side):
        try:
            if not isinstance(kps, list) or len(kps) < HAND_SLICES[side][1]:
                return False
            hand = kps[HAND_SLICES[side][0] : HAND_SLICES[side][1]]
            if len(hand) != 21:
                return False
            values = [(float(p[0]), float(p[1]), float(p[2]) if len(p) >= 3 else 1.0) for p in hand]
            if any(not (math.isfinite(x) and math.isfinite(y)) for x, y, v in values):
                return False
            vis = [v if math.isfinite(v) else 0.0 for x, y, v in values]
            return sum(vis) / len(vis) >= self.min_hand_visibility
        except (TypeError, ValueError, IndexError, KeyError, OverflowError):
            return False

    def _select_person(self, instance_id, persons, side="right"):
        valid = [p for p in persons if isinstance(p, dict) and isinstance(p.get("keypoints"), list)]
        if not valid:
            return None

        def score(p):
            s = p.get("score", 0.0)
            return float(s) if isinstance(s, (int, float)) and not isinstance(s, bool) else 0.0

        now = time.monotonic()
        locked_id = self._person_lock.get(instance_id)
        locked = next((p for p in valid if p.get("id") == locked_id), None)
        if locked is not None and self._hand_visible(locked.get("keypoints"), side):
            self._person_seen[instance_id] = now
            return locked
        # Keep a briefly occluded tracked person instead of jumping to a bystander.
        if locked is not None and now - self._person_seen.get(instance_id, 0.0) < 0.5:
            return locked
        visible = [p for p in valid if self._hand_visible(p.get("keypoints"), side)]
        if not visible:
            return locked or max(valid, key=score)
        chosen = max(visible, key=score)
        self._person_lock[instance_id] = chosen.get("id")
        self._person_seen[instance_id] = now
        return chosen

    def accept(self, payload: dict, instance_id=None) -> bool:
        with self._command_lock:
            return self._accept(payload, instance_id)

    def _accept(self, payload: dict, instance_id=None) -> bool:
        with self._lock:
            if instance_id is not None:
                stream = self._streams.get(instance_id)
                streams = {instance_id: stream} if stream is not None else {}
            elif len(self._streams) == 1:
                streams = dict(self._streams)
            elif len(self._streams) > 1:
                self._reject("multiple streams: instance_id is required")
                return False
            else:
                streams = {}
        if not streams:
            return False
        persons, pose_stamp = self._pose2d_persons(payload)
        if not persons:
            for stream in streams.values():
                stream["input_error"] = "requires persons[] and finite positive Unix capture timestamp"
            self._reject("pose2d contract: persons[] and capture timestamp required")
            return False
        wrote = False
        for instance_id, stream in streams.items():
            now = time.monotonic()
            if now - stream["last_command_monotonic"] < 1.0 / self.max_hz:
                self._reject("throttled")
                continue
            side = stream["side"]
            try:
                person = self._select_person(instance_id, persons, side)
            except (TypeError, ValueError, IndexError, KeyError, OverflowError) as error:
                stream["input_error"] = f"malformed keypoints: {error}"
                self._reject(stream["input_error"])
                continue
            kps = person.get("keypoints") if person else None
            if not kps or len(kps) < HAND_SLICES[side][1]:
                stream.update(
                    input_error=f"pose hands not enabled: need {HAND_SLICES[side][1]} keypoints, got {len(kps or [])}",
                    hand_error=None,
                )
                self._reject(stream["input_error"])
                continue
            age_ms = int(time.time() * 1000) - pose_stamp
            if age_ms < -self.future_tolerance_ms or age_ms > self.max_obs_age_ms:
                stream["input_error"] = (
                    f"future timestamp: {-age_ms} ms ahead"
                    if age_ms < 0
                    else f"stale observation: {age_ms} ms"
                )
                self._reject(stream["input_error"])
                continue
            stream.update(input_error="", input_stamp_ms=pose_stamp)
            stream["hand_landmarks"] = list(kps[HAND_SLICES[side][0] : HAND_SLICES[side][1]])
            try:
                side_flexions = pose2d_flexions(kps, side, min_visibility=self.min_hand_visibility)
            except (ValueError, TypeError, IndexError, OverflowError):
                side_flexions = {}
            if not side_flexions:
                other_side = "left" if side == "right" else "right"
                try:
                    other = (
                        "visible"
                        if pose2d_flexions(kps, other_side, min_visibility=self.min_hand_visibility)
                        else "not visible"
                    )
                except (ValueError, TypeError, IndexError, OverflowError):
                    other = "malformed or not visible"
                stream.update(
                    hand_error=f"bound {side} hand not visible (other hand {other}; check bound_side/hands/visibility)",
                    input_error="",
                )
                self._reject(stream["hand_error"])
                continue
            values = [side_flexions.get(n, 0.0) for n in ("thumb", "index", "middle", "ring", "pinky")]
            sink = stream.get("sink")
            if sink is None:
                self._reject("control sink not initialized")
                continue
            stream["hand_error"] = ""
            if stream.get("paused"):
                continue
            stream["sink_seq"] = stream.get("sink_seq", 0) + 1
            outcome = sink.submit(
                {
                    "schema": "motus.control/1",
                    "mode": "joint_position",
                    "dof": 5,
                    "values": values,
                    "source": FLEX_SOURCE,
                    "priority": 50,
                    "seq": stream["sink_seq"],
                    "stamp_ms": pose_stamp,
                    "obs_stamp_ms": pose_stamp,
                    "ttl_ms": max(200, self.max_obs_age_ms),
                }
            )
            if not outcome.applied:
                self._reject(f"control sink: {outcome.verdict.value} {outcome.reason}")
                continue
            admitted = stream.get("admitted")
            if admitted is None:
                continue
            now, now_ms = time.monotonic(), int(time.time() * 1000)
            if stream.get("confirmed") and (stream.get("starved") or not stream.get("energized")):
                try:
                    self._energize(instance_id)
                    stream.update(starved=False, energized=True)
                    logger.info(
                        "hand_imitate[%s] torque applied on bound %s on valid hand frame",
                        instance_id,
                        stream.get("side"),
                    )
                except Exception as error:
                    with self._lock:
                        self._last_error = f"{type(error).__name__}: {error}"
                    self._release(instance_id)
                    self._stop_streams()
                    self._reject(f"energize failed: {error}")
                    continue
                with self._lock:
                    self._last_error = ""
            if outcome.verdict == Verdict.CLAMPED:
                self._reject("control sink clamped curl values")
            ages = stream.setdefault("obs_ages_ms", [])
            ages.append(age_ms)
            del ages[:-200]
            if self._apply_flexions(instance_id, stream, payload, admitted, now, now_ms, side_flexions):
                wrote = True
        return wrote

    def _on_watchdog(self):
        with self._command_lock:
            self._tick_watchdog()

    def _tick_watchdog(self):
        with self._lock:
            streams = dict(self._streams)
        for instance_id, stream in streams.items():
            if stream.get("paused") or stream.get("sink") is None:
                continue
            sink = stream["sink"]
            outcome = sink.tick()
            if outcome is not None:
                self._reject(f"control sink: {outcome.verdict.value} {outcome.reason}")
            # Immediate energize can precede the first command, when the sink's own
            # watchdog is not yet armed. Release torque if no frame arrives.
            if (
                stream.get("energized")
                and not sink.stats()["active"]
                and (time.monotonic() - stream["last_data_monotonic"]) * 1000 > self.watchdog_ms
            ):
                self._sink_watchdog(instance_id)
